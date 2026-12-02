//! Diagnostic (cargo feature `sched_trace`): ring of scheduler events, read as /scheme/sys/schedtrace together with a
//! list of all contexts (debug id, pid, name, state flags). Used to find why a runnable context goes unscheduled for
//! seconds (task 10 / issue #18). Kinds: 1 block, 2 unblock (target cpu), 3 switch_to (prev, next), 4 direct-switch
//! fallback (caller, target; why in b's high bits), 5 drain enqueued into the run queue, 6 drain dropped (reason),
//! 7 drain requeued (lock busy), 8 schedule() picked (next sched ctxt, prev sched ctxt), 9 direct-switch-back, 10 steal.
use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

const N: usize = 1 << 17;
static NEXT: AtomicUsize = AtomicUsize::new(0);
static TIME: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];
static META: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];

#[inline]
pub fn record(kind: u8, a: u64, b: u64) {
    let (ticks, freq): (u64, u64);
    unsafe {
        core::arch::asm!("mrs {}, cntpct_el0", out(reg) ticks, options(nomem, nostack));
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq, options(nomem, nostack));
    }
    let t = (ticks as u128 * 1_000_000_000 / freq as u128) as u64;
    let cpu = crate::cpu_id().get() as u64;
    let i = NEXT.fetch_add(1, Ordering::Relaxed) % N;
    META[i].store(((kind as u64) << 56) | (cpu << 48) | ((a & 0xFF_FFFF) << 24) | (b & 0xFF_FFFF), Ordering::Relaxed);
    TIME[i].store(t | 1, Ordering::Release);
}

pub fn dump() -> alloc::string::String {
    use core::fmt::Write;
    let mut s = alloc::string::String::new();
    let next = NEXT.load(Ordering::Relaxed);
    let (start, n) = if next >= N { (next % N, N) } else { (0, next) };
    for k in 0..n {
        let i = (start + k) % N;
        let t = TIME[i].load(Ordering::Acquire);
        if t == 0 {
            continue;
        }
        let m = META[i].load(Ordering::Relaxed);
        let _ = writeln!(s, "SCHT {} {} {} {} {}", t & !1, m >> 56, (m >> 48) & 0xFF, (m >> 24) & 0xFF_FFFF, m & 0xFF_FFFF);
    }
    s
}
