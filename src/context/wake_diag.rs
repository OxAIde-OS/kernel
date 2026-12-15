//! Diagnostic (cargo feature `wake_diag`, aarch64): who failed to wake whom (old-tracker#34, #36).
//!
//! Lock-free table of relaxed atomics indexed by `debug_id & (SLOTS - 1)` (the slot stores the id, a newer context
//! simply takes the slot over). Nothing is stored in `Context`. Per context: the last block (reason, argument =
//! scheme id/call tag or futex physical address, time, armed timeout deadline), the last unblock attempt on it (time,
//! CPU, whether the status changed, call site), and the last time the scheduler's timeout path fired for it.
//! Read together with per-CPU timer queues and per-scheme request/response state as /scheme/sys/wakediag.
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

const SLOTS: usize = 8192;
pub const MAX_CPUS: usize = 8;

pub struct Slot {
    pub id: AtomicU64,
    /// `&'static str` block reason: ptr | len << 48
    pub blk_reason: AtomicU64,
    /// kind << 56 | value: 1 = scheme call (scheme id << 32 | tag), 2 = futex (physical address)
    pub blk_arg: AtomicU64,
    pub blk_t: AtomicU64,
    /// armed timeout deadline (monotonic ns) at the time of the block, 0 = none
    pub blk_wake: AtomicU64,
    /// futex virtual address (to detect a physical remap while sleeping)
    pub blk_va: AtomicU64,
    pub wk_t: AtomicU64,
    /// cpu << 56 | changed << 48 | 0 (unused)
    pub wk_info: AtomicU64,
    /// `&'static Location` of the unblock caller
    pub wk_loc: AtomicU64,
    pub wk_n: AtomicU64,
    pub wk_nochange: AtomicU64,
    pub tmo_t: AtomicU64,
    pub tmo_n: AtomicU64,
}

impl Slot {
    const fn new() -> Self {
        Self {
            id: AtomicU64::new(0),
            blk_reason: AtomicU64::new(0),
            blk_arg: AtomicU64::new(0),
            blk_t: AtomicU64::new(0),
            blk_wake: AtomicU64::new(0),
            blk_va: AtomicU64::new(0),
            wk_t: AtomicU64::new(0),
            wk_info: AtomicU64::new(0),
            wk_loc: AtomicU64::new(0),
            wk_n: AtomicU64::new(0),
            wk_nochange: AtomicU64::new(0),
            tmo_t: AtomicU64::new(0),
            tmo_n: AtomicU64::new(0),
        }
    }
    fn reset(&self, id: u64) {
        self.blk_reason.store(0, Relaxed);
        self.blk_arg.store(0, Relaxed);
        self.blk_t.store(0, Relaxed);
        self.blk_wake.store(0, Relaxed);
        self.blk_va.store(0, Relaxed);
        self.wk_t.store(0, Relaxed);
        self.wk_info.store(0, Relaxed);
        self.wk_loc.store(0, Relaxed);
        self.wk_n.store(0, Relaxed);
        self.wk_nochange.store(0, Relaxed);
        self.tmo_t.store(0, Relaxed);
        self.tmo_n.store(0, Relaxed);
        self.id.store(id, Relaxed);
    }
}

static TABLE: [Slot; SLOTS] = [const { Slot::new() }; SLOTS];

/// Per CPU: timeout scans done by the scheduler, timeouts that fired, run-queue timer entries put back (lock busy).
pub static SCANS: [AtomicU64; MAX_CPUS] = [const { AtomicU64::new(0) }; MAX_CPUS];
pub static FIRED: [AtomicU64; MAX_CPUS] = [const { AtomicU64::new(0) }; MAX_CPUS];
pub static REQUEUED: [AtomicU64; MAX_CPUS] = [const { AtomicU64::new(0) }; MAX_CPUS];

#[inline]
pub fn now_ns() -> u64 {
    let (ticks, freq): (u64, u64);
    unsafe {
        core::arch::asm!("mrs {}, cntpct_el0", out(reg) ticks, options(nomem, nostack));
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq, options(nomem, nostack));
    }
    (ticks as u128 * 1_000_000_000 / freq as u128) as u64
}

pub fn slot_of(id: u32) -> Option<&'static Slot> {
    let s = &TABLE[id as usize & (SLOTS - 1)];
    (s.id.load(Relaxed) == id as u64).then_some(s)
}

fn claim(id: u32) -> &'static Slot {
    let s = &TABLE[id as usize & (SLOTS - 1)];
    if s.id.load(Relaxed) != id as u64 {
        s.reset(id as u64);
    }
    s
}

/// `Context::block` took a runnable context to Blocked. `wake` is the timeout deadline already armed (0 = none).
#[inline]
pub fn blocked(id: u32, reason: &'static str, wake: Option<u128>) {
    let s = claim(id);
    s.blk_reason.store((reason.as_ptr() as u64 & 0xFFFF_FFFF_FFFF) | (reason.len() as u64) << 48, Relaxed);
    s.blk_arg.store(0, Relaxed);
    s.blk_wake.store(wake.map_or(0, |w| w as u64), Relaxed);
    s.blk_t.store(now_ns(), Relaxed);
}

/// The block's argument: kind 1 = scheme call (scheme id, tag), 2 = futex (physical address).
#[inline]
pub fn blk_arg(id: u32, kind: u64, val: u64) {
    claim(id).blk_arg.store(kind << 56 | (val & 0x00FF_FFFF_FFFF_FFFF), Relaxed);
}

/// The futex virtual address the context sleeps on.
#[inline]
pub fn blk_va(id: u32, va: u64) {
    claim(id).blk_va.store(va, Relaxed);
}

/// unblock_context ran on the context: `changed` = the status really went Blocked -> Runnable.
#[inline]
pub fn woke(id: u32, changed: bool, loc: &'static core::panic::Location<'static>) {
    let s = claim(id);
    s.wk_t.store(now_ns(), Relaxed);
    s.wk_info.store((crate::cpu_id().get() as u64) << 56 | (changed as u64) << 48, Relaxed);
    s.wk_loc.store(loc as *const _ as u64, Relaxed);
    s.wk_n.fetch_add(1, Relaxed);
    if !changed {
        s.wk_nochange.fetch_add(1, Relaxed);
    }
}

/// The scheduler's timeout path cleared `wake` and made the context runnable.
#[inline]
pub fn timeout_fired(id: u32) {
    let s = claim(id);
    s.tmo_t.store(now_ns(), Relaxed);
    s.tmo_n.fetch_add(1, Relaxed);
    let c = crate::cpu_id().get() as usize;
    if c < MAX_CPUS {
        FIRED[c].fetch_add(1, Relaxed);
    }
}

#[inline]
pub fn scan() {
    let c = crate::cpu_id().get() as usize;
    if c < MAX_CPUS {
        SCANS[c].fetch_add(1, Relaxed);
    }
}

#[inline]
pub fn requeued() {
    let c = crate::cpu_id().get() as usize;
    if c < MAX_CPUS {
        REQUEUED[c].fetch_add(1, Relaxed);
    }
}

/// Text of a `&'static str` stored as ptr | len << 48.
pub fn reason_str(v: u64) -> &'static str {
    if v == 0 {
        return "";
    }
    let len = (v >> 48) as usize;
    let ptr = (v & 0xFFFF_FFFF_FFFF) as usize | 0xFFFF_0000_0000_0000;
    unsafe { core::str::from_utf8_unchecked(core::slice::from_raw_parts(ptr as *const u8, len)) }
}

pub fn loc_str(v: u64) -> (&'static str, u32) {
    if v == 0 {
        return ("", 0);
    }
    let l = unsafe { &*(v as *const core::panic::Location<'static>) };
    (l.file(), l.line())
}
