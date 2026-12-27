//! # Context management
//!
//! For resources on contexts, please consult [wikipedia](https://en.wikipedia.org/wiki/Context_switch) and  [osdev](https://wiki.osdev.org/Context_Switching)

use alloc::{
    collections::{BTreeMap, BTreeSet},
    sync::{Arc, Weak},
};
use core::{cell::Ref, cmp::Reverse, num::NonZeroUsize, ops::Deref};
use syscall::MAX_CPU_COUNT;

use crate::{
    context::memory::AddrSpaceWrapper,
    cpu_set::{LogicalCpuId, LogicalCpuSet},
    cpu_stats::{CpuState, CpuStatsData},
    ipi::IpiKind,
    memory::{RmmA, RmmArch, TableKind},
    percpu::{self, get_percpu_block, PercpuBlock},
    sync::{
        ArcRwLockWriteGuard, CleanLockToken, LockToken, RwLock, RwLockReadGuard, RwLockWriteGuard,
        L1, L2, L3, L4,
    },
    syscall::error::Result,
};

use self::context::Kstack;
pub use self::{
    context::{BorrowedHtBuf, Context, Status},
    switch::switch,
};

pub type ContextLock = RwLock<L4, Context>;
pub type ArcContextLockWriteGuard = ArcRwLockWriteGuard<L4, Context>;

#[cfg(target_arch = "aarch64")]
#[path = "arch/aarch64.rs"]
mod arch;

#[cfg(target_arch = "x86")]
#[path = "arch/x86.rs"]
mod arch;

#[cfg(target_arch = "x86_64")]
#[path = "arch/x86_64.rs"]
mod arch;

#[cfg(target_arch = "riscv64")]
#[path = "arch/riscv64.rs"]
mod arch;

/// Context struct
pub mod context;

/// Context switch function
pub mod switch;
#[cfg(feature = "wake_stats")]
pub mod wake_stats;
#[cfg(feature = "wake_diag")]
pub mod wake_diag;

/// File struct - defines a scheme and a file number
pub mod file;

/// Memory struct - contains a set of pages for a context
pub mod memory;

/// Signal handling
pub mod signal;

/// Timeout handling
pub mod timeout;

pub use self::switch::switch_finish_hook;

/// Maximum context files
pub const CONTEXT_MAX_FILES: usize = 65_536;

pub use self::arch::empty_cr3;

// Set of weak references to all contexts available for scheduling. The only strong references are
// the context file descriptors.
pub(crate) static CONTEXTS: RwLock<L2, BTreeSet<ContextRef>> = RwLock::new(BTreeSet::new());

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ContextQueueKey {
    vd: u64,
    rem_slice: Reverse<u64>,
    ctxt_id: u32,
}

#[derive(Debug)]
pub struct ContextQueueValue {
    vtime: u64,
    weight: u64,
    context_ref: WeakContextRef,
}

#[derive(Debug)]
pub struct RunContextData {
    queue: BTreeMap<ContextQueueKey, ContextQueueValue>,
    timers: BTreeSet<(u128, WeakContextRef)>, // (wake, context)
    /// Prune stale timers (contexts woken before their deadline) once `timers` grows past this.
    timers_prune_at: usize,
    v: u64,
    total_weight: u64,
    min_vtime: u64,
}

impl RunContextData {
    pub const fn new() -> Self {
        Self {
            queue: BTreeMap::new(),
            timers: BTreeSet::new(),
            timers_prune_at: 256,
            v: 0,
            total_weight: 0,
            min_vtime: 0,
        }
    }
    #[cfg(feature = "ctx_leak")]
    pub fn timers_len(&self) -> usize {
        self.timers.len()
    }

    #[cfg(feature = "wake_diag")]
    pub fn diag_timers(&self) -> alloc::vec::Vec<(u128, WeakContextRef)> {
        self.timers.iter().cloned().collect()
    }
    pub fn is_stealable(&self) -> bool {
        !self.queue.is_empty()
    }
    fn queue_insert(&mut self, k: ContextQueueKey, v: ContextQueueValue) {
        // it is forbidden to push kmain context
        /*
        if let Some(ctx) = v.context_ref.upgrade() {
            let mut t = unsafe { CleanLockToken::new() };
            if let Some(g) = ctx.try_read(t.token()) {
                if !g.userspace {
                    panic!(
                        "CPU {} was trying to push {:?} {id}",
                        crate::cpu_id().get(),
                        g.name.as_str(),
                    );
                }
            }
        }
        */
        self.queue.insert(k, v);
    }
}

/// Get the global schemes list, const
pub fn contexts(token: LockToken<'_, L1>) -> RwLockReadGuard<'_, L2, BTreeSet<ContextRef>> {
    CONTEXTS.read(token)
}

/// Get per cpu contexts, mutable
pub fn contexts_mut(token: LockToken<'_, L1>) -> RwLockWriteGuard<'_, L2, BTreeSet<ContextRef>> {
    CONTEXTS.write(token)
}

/// True if this context was force-killed (`ContextVerb::ForceKill` on another CPU) before it got to block.
/// `being_sigkilled` is only copied to the per-CPU flag when a context is switched in, so a thread that was
/// running (not blocked) when the kill came would otherwise go to sleep in its next blocking call and never be
/// woken again (SP3 i25: the last thread of cosmic-comp stuck in EventQueue::read after logout). Arms the
/// exit-at-syscall-return flag; the caller must return EINTR instead of blocking.
pub fn sigkill_pending(ctx: &Context) -> bool {
    if !ctx.being_sigkilled {
        return false;
    }
    crate::percpu::PercpuBlock::current()
        .switch_internals
        .being_sigkilled
        .set(true);
    static SEEN: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
    if SEEN.fetch_add(1, core::sync::atomic::Ordering::Relaxed) < 32 {
        warn!("KILLRACE: pid {} '{}' was force-killed before it blocked; not blocking", ctx.pid, ctx.name);
    }
    true
}

#[track_caller]
pub fn unblock_context(context_lock: &Arc<ContextLock>, token: &mut LockToken<'_, L3>) -> bool {
    let cpu_id = {
        let mut guard = context_lock.write(token.token());
        if !guard.unblock_no_ipi() {
            #[cfg(feature = "wake_diag")]
            wake_diag::woke(guard.debug_id, false, core::panic::Location::caller());
            let guard_runnable = guard.status.is_runnable();
            let guard_cpu_id = guard.cpu_id;
            if guard_runnable {
                // Already set to runnable externally (e.g. by try_stop_context or a timer): it may not
                // be queued yet, so it must still be woken. Upstream dropped this branch; without it
                // such wake-ups are lost (OxAIde-OS/kernel#20, #36: xhcid got no interrupts).
                drop(guard);
                wakeup_context(context_lock, guard_cpu_id, token);
            }
            return false;
        }
        #[cfg(feature = "wake_diag")]
        wake_diag::woke(guard.debug_id, true, core::panic::Location::caller());
        #[cfg(feature = "wake_stats")]
        wake_stats::wake(
            guard.debug_id,
            guard.cpu_id.map_or(false, |c| c != crate::cpu_id()),
        );
        #[cfg(feature = "wake_idle")]
        {
            // The woken context's CPU is the waking one: if another CPU it may use is idle, send it there (IPI) so it
            // runs now instead of when this CPU next switches.
            let me = crate::cpu_id();
            let mut target = guard.cpu_id;
            if target.map_or(true, |c| c == me) {
                for i in 0..crate::cpu_count() {
                    let c = crate::cpu_set::LogicalCpuId::new(i);
                    if c != me
                        && guard.sched_affinity.contains(c)
                        && crate::context::switch::IDLE_CPUS[i as usize].load(core::sync::atomic::Ordering::Relaxed)
                    {
                        target = Some(c);
                        break;
                    }
                }
            }
            target
        }
        #[cfg(all(feature = "wake_affine", not(feature = "wake_idle")))]
        {
            // Run the woken context on the CPU that wakes it when its affinity allows: the waker (a process that just
            // queued a scheme request or posted a response) is about to block, so the woken one runs at once, with no
            // IPI and no wfi exit on another CPU.
            let me = crate::cpu_id();
            if guard.sched_affinity.contains(me) {
                Some(me)
            } else {
                guard.cpu_id
            }
        }
        #[cfg(not(any(feature = "wake_affine", feature = "wake_idle")))]
        guard.cpu_id
    };

    wakeup_context(context_lock, cpu_id, token);

    true
}

pub fn wakeup_context(
    context_lock: &Arc<ContextLock>,
    cpu_id: Option<LogicalCpuId>,
    token: &mut LockToken<'_, L3>,
) {
    let weak = WeakContextRef(Arc::downgrade(context_lock));
    let curr_cpu = crate::cpu_id();

    let target_cpu = cpu_id.unwrap_or(curr_cpu);
    #[cfg(feature = "irq_trace")]
    crate::irq_trace::record(7, target_cpu.get() as u32);

    if target_cpu != curr_cpu
        && let Some(percpu) = get_percpu_block(target_cpu)
    {
        // non-local wakeup
        percpu.diag_wake_add(0, 1);
        percpu
            .switch_internals
            .ipi_context_wakeup_list
            .lock(token.token())
            .push(weak);
        // Only the CPU that owns the context needs to look at its list.
        #[cfg(feature = "irq_trace")]
        crate::irq_trace::record(4, target_cpu.get() as u32);
        crate::ipi::ipi_single(IpiKind::Wakeup, percpu);
        return;
    }

    // local wakeup
    PercpuBlock::current().diag_wake_add(0, 1);
    #[cfg(any(feature = "preempt_wake", feature = "preempt_wake_sys", feature = "preempt_wake_irq"))]
    PercpuBlock::current().switch_internals.need_resched.set(true);
    PercpuBlock::current()
        .switch_internals
        .local_wakeup_list
        .borrow_mut()
        .push(weak);
}

pub fn init(token: &mut CleanLockToken, kstack: Kstack) {
    let owner = None; // kmain not owned by any fd
    let mut context = Context::new(owner, kstack).expect("failed to create kmain context");
    (0..MAX_CPU_COUNT)
        .map(|e| LogicalCpuId::new(e))
        .for_each(|e| context.sched_affinity.atomic_clear(e));
    context.sched_affinity.atomic_set(crate::cpu_id());

    context.name.clear();
    context.name.push_str("[kmain]");

    #[cfg(feature = "profiling")]
    {
        crate::profiling::DBG_ID_MAP
            .write(token.token())
            .insert(context.debug_id, context.name);
    }

    self::arch::EMPTY_CR3.call_once(|| RmmA::table(TableKind::User));

    context.status = Status::Runnable;
    context.running = true;
    context.cpu_id = Some(crate::cpu_id());

    let context_lock = Arc::new(ContextLock::new(context));

    let context_ref = ContextRef(Arc::clone(&context_lock));
    contexts_mut(token.token().downgrade()).insert(context_ref.clone());
    // Set this as current context and idle context, but don't treat it as regular context queue
    unsafe {
        let percpu = PercpuBlock::current();
        percpu
            .switch_internals
            .set_current_context(Arc::clone(&context_lock));
        percpu
            .switch_internals
            .set_sched_context(Arc::clone(&context_lock));
        percpu.switch_internals.set_idle_context(context_lock);
    }
}

// TODO: Maybe use lock tokens to forbid holding this reference across context::switch (where the
// RefCell's borrow_mut will fail if the reference is kept?)? If so, maybe even avoid `RefCell`
// entirely, if it can be done sufficiently rigorously and without breaking soundness?
pub fn current() -> Ref<'static, Arc<ContextLock>> {
    PercpuBlock::current().switch_internals.current_context()
}

pub fn try_current() -> Ref<'static, Option<Arc<ContextLock>>> {
    PercpuBlock::current()
        .switch_internals
        .current_context_raw()
}
pub fn is_current(context: &Arc<ContextLock>) -> bool {
    PercpuBlock::current()
        .switch_internals
        .current_context_raw()
        .as_ref()
        .is_some_and(|current| Arc::ptr_eq(current, context))
}

#[derive(Clone)]
pub struct ContextRef(pub Arc<ContextLock>);
impl Deref for ContextRef {
    type Target = Arc<ContextLock>;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl Ord for ContextRef {
    fn cmp(&self, other: &Self) -> core::cmp::Ordering {
        Ord::cmp(&Arc::as_ptr(&self.0), &Arc::as_ptr(&other.0))
    }
}
impl PartialOrd for ContextRef {
    fn partial_cmp(&self, other: &Self) -> Option<core::cmp::Ordering> {
        Some(Ord::cmp(self, other))
    }
}
impl PartialEq for ContextRef {
    fn eq(&self, other: &Self) -> bool {
        Ord::cmp(self, other) == core::cmp::Ordering::Equal
    }
}
impl Eq for ContextRef {}

#[derive(Clone)]
pub struct WeakContextRef(pub Weak<ContextLock>);
impl WeakContextRef {
    pub fn upgrade(&self) -> Option<Arc<ContextLock>> {
        self.0.upgrade()
    }
}

impl Ord for WeakContextRef {
    fn cmp(&self, other: &Self) -> core::cmp::Ordering {
        Ord::cmp(&Weak::as_ptr(&self.0), &Weak::as_ptr(&other.0))
    }
}
impl PartialOrd for WeakContextRef {
    fn partial_cmp(&self, other: &Self) -> Option<core::cmp::Ordering> {
        Some(Ord::cmp(self, other))
    }
}
impl PartialEq for WeakContextRef {
    fn eq(&self, other: &Self) -> bool {
        Ord::cmp(self, other) == core::cmp::Ordering::Equal
    }
}
impl Eq for WeakContextRef {}
impl core::fmt::Debug for WeakContextRef {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:p}", Weak::as_ptr(&self.0))
    }
}

/// Spawn a context from a function.
pub fn spawn(
    userspace_allowed: bool,
    owner_proc_id: Option<NonZeroUsize>,
    func: extern "C" fn(),
    token: &mut CleanLockToken,
) -> Result<Arc<ContextLock>> {
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    let cpu_id = percpu::PercpuBlock::current()
        .misc_arch_info
        .apic_id_opt
        .get()
        .map(|e| e.get());

    #[cfg(all(not(target_arch = "x86"), not(target_arch = "x86_64")))]
    let cpu_id = None;

    let stack = Kstack::new(cpu_id)?;

    let mut context = Context::new(owner_proc_id, stack)?;

    let _ = context.set_addr_space(Some(AddrSpaceWrapper::new()?), token.downgrade());
    context
        .arch
        .setup_initial_call(&context.kstack, func, userspace_allowed);

    context.userspace = userspace_allowed;

    let context_lock = Arc::new(ContextLock::new(context));
    #[cfg(feature = "ctx_leak")]
    ALL_CONTEXTS.lock().push(Arc::downgrade(&context_lock));
    let context_ref = ContextRef(Arc::clone(&context_lock));
    contexts_mut(token.downgrade()).insert(context_ref);

    Ok(context_lock)
}

/// A guard that disables preemption for a context while it is alive.
///
/// This guard is used to ensure that a sequence of operations is atomic with respect to preemption.
/// It automatically re-enables preemption when dropped.
///
/// Because the guard must hold a mutable reference to the `CleanLockToken` to re-enable preemption
/// in `Drop`, it consumes the token. The `token()` method allows re-borrowing the token for use
/// within the guard's scope.
pub struct PreemptGuardL1<'a> {
    context: &'a ContextLock,
    token: &'a mut LockToken<'a, L1>,
}

impl<'a> PreemptGuardL1<'a> {
    pub fn new(context: &'a ContextLock, token: &'a mut LockToken<'a, L1>) -> PreemptGuardL1<'a> {
        context.write(token.token()).preempt_locks += 1;
        PreemptGuardL1 { context, token }
    }

    /// Get a mutable reference to the underlying `LockToken<L1>`.
    pub fn token(&mut self) -> &mut LockToken<'a, L1> {
        self.token
    }
}

impl Drop for PreemptGuardL1<'_> {
    fn drop(&mut self) {
        self.context.write(self.token.token()).preempt_locks -= 1;
    }
}

pub fn get_contexts_stats(token: &mut CleanLockToken) -> [usize; 6] {
    let alive = contexts(token.downgrade()).len();

    let mut running = 0;
    let mut switches = 0;
    let mut syscall_switches = 0;
    let mut idling_cpu = 0;

    for percpu in crate::percpu::all_percpu_blocks() {
        let queue = percpu.switch_internals.run_queue.lock().queue.len();
        let is_idle = percpu.stats.get_state() as u8 == CpuState::Idle as u8;

        running += queue + if !is_idle { 1 } else { 0 };

        let data = CpuStatsData::from(&percpu.stats);
        switches += data.context_switches as usize;
        syscall_switches += data.syscall_switches as usize;

        if is_idle {
            idling_cpu += 1;
        }
    }

    let blocked = alive.saturating_sub(running);

    [
        alive,
        running,
        blocked,
        switches,
        syscall_switches,
        idling_cpu,
    ]
}

#[cfg(feature = "ctx_leak")]
pub static ALL_CONTEXTS: spin::Mutex<alloc::vec::Vec<alloc::sync::Weak<ContextLock>>> = spin::Mutex::new(alloc::vec::Vec::new());

/// Contexts that are no longer in the context list but still have strong references.
#[cfg(feature = "ctx_leak")]
pub fn ctx_leak_report(token: &mut CleanLockToken) -> alloc::string::String {
    use alloc::{format, string::String, vec::Vec};
    let all: Vec<_> = {
        let mut g = ALL_CONTEXTS.lock();
        g.retain(|w| w.strong_count() > 0);
        g.iter().filter_map(|w| w.upgrade()).collect()
    };
    let listed: alloc::collections::BTreeSet<usize> =
        contexts(token.token().downgrade()).iter().map(|c| Arc::as_ptr(&c.0) as usize).collect();
    let mut out = String::new();
    let mut n = 0usize;
    for c in all.iter() {
        if listed.contains(&(Arc::as_ptr(c) as usize)) {
            continue;
        }
        n += 1;
        if n <= 12 {
            let hs = crate::scheme::proc::ctx_handles(c, token);
            let g = c.read(token.token());
            out += &format!(
                "ctxleak: id {} strong {} weak {} status {:?} reason {} files_strong {} has_as {} owner {:?} name {} handles{}\n",
                g.debug_id, Arc::strong_count(c) - 1, Arc::weak_count(c), g.status, g.status_reason,
                Arc::strong_count(&g.files), g.addr_space.is_some(), g.owner_proc_id, g.name.as_str(),
                hs,
            );
        }
    }
    // descriptions that are alive but in no context's fd table
    let mut in_tables: alloc::collections::BTreeSet<usize> = alloc::collections::BTreeSet::new();
    let ctxs: Vec<Arc<ContextLock>> = contexts(token.token().downgrade()).iter().map(|c| Arc::clone(&c.0)).collect();
    for c in ctxs.iter() {
        let mut g = c.read(token.token());
        let (ctx, mut tok) = g.token_split();
        let files = ctx.files.read(tok.token());
        for (_, f) in files.enumerate_fds() {
            in_tables.insert(Arc::as_ptr(&f.description) as usize);
        }
    }
    let descs: Vec<_> = {
        let mut g = file::ALL_DESCS.lock();
        g.retain(|w| w.strong_count() > 0);
        g.iter().filter_map(|w| w.upgrade()).collect()
    };
    let mut dn = 0usize;
    let mut dout = String::new();
    for d in descs.iter() {
        if in_tables.contains(&(Arc::as_ptr(d) as usize)) {
            continue;
        }
        dn += 1;
        if dn <= 10 {
            let num = d.read(token.token()).number;
            let hk = crate::scheme::proc::handle_kind(num, token);
            let g = d.read(token.token());
            dout += &format!("handle_kind {} ", hk);
            dout += &format!("descleak: scheme {:?} number {} strong {} flags {:#x}\n", g.scheme_ref.upgrade().map(|s| s.scheme_id().get()).ok(), g.number, Arc::strong_count(d) - 1, g.flags);
        }
    }
    out += &format!("descleak_total: {}\n", dn);
    out += &dout;
    let mut timers_total = 0usize;
    for percpu in crate::percpu::all_percpu_blocks() {
        timers_total += percpu.switch_internals.run_queue.lock().timers_len();
    }
    format!(
        "timers_len: {}\nctxleak_total: {}\nfdtbl_live: {}\nfiledesc_live: {}\n",
        timers_total,
        n,
        context::FDTBL_LIVE.load(core::sync::atomic::Ordering::Relaxed),
        file::FD_LIVE.load(core::sync::atomic::Ordering::Relaxed)
    ) + &out
}
