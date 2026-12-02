//! Diagnostic (cargo feature `irq_trace`): lock-free ring of interrupt timestamps, readable as /scheme/sys/irqtrace.
//! Kinds: 1 = IRQ entry (GIC acknowledged, before dispatch), 2 = irq scheme `irq_trigger` start, 3 = events posted to
//! the scheme's readers (the driver is now runnable); 4 = IPI sent (irq field: target cpu), 5 = Wakeup IPI taken (cpu),
//! 6 = about to switch after the IPI, 7 = wakeup_context entered (target cpu), 8 = idle loop about to wfi / spin,
//! 9 = idle loop resumed (cpu in irq field). Times are CLOCK_MONOTONIC ns, the same clock userspace reads
//! from /scheme/time/1, so they can be lined up with the LAT records of the network daemons.
use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

const N: usize = 8192;
static NEXT: AtomicUsize = AtomicUsize::new(0);
static META: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];
static TIME: [AtomicU64; N] = [const { AtomicU64::new(0) }; N];

#[inline]
pub fn record(kind: u32, irq: u32) {
    let t = {
        let ticks: u64;
        let freq: u64;
        unsafe {
            core::arch::asm!("mrs {}, cntpct_el0", out(reg) ticks);
            core::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq);
        }
        (ticks as u128 * 1_000_000_000 / freq as u128) as u64
    };
    let i = NEXT.fetch_add(1, Ordering::Relaxed) % N;
    META[i].store(((kind as u64) << 32) | irq as u64 | (1 << 63), Ordering::Relaxed);
    TIME[i].store(t, Ordering::Release);
}

pub fn dump() -> alloc::vec::Vec<u8> {
    use core::fmt::Write;
    let mut s = alloc::string::String::new();
    let next = NEXT.load(Ordering::Relaxed);
    let (start, n) = if next >= N { (next % N, N) } else { (0, next) };
    for k in 0..n {
        let i = (start + k) % N;
        let m = META[i].load(Ordering::Relaxed);
        if m >> 63 == 0 {
            continue;
        }
        let _ = writeln!(s, "IRQT {} {} {}", (m >> 32) & 0xFF, m as u32, TIME[i].load(Ordering::Acquire));
    }
    s.into_bytes()
}
