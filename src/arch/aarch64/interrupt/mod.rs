//! Interrupt instructions

use core::arch::asm;

#[macro_use]
pub mod handler;

pub mod exception;
pub mod irq;
pub mod syscall;
pub mod trace;

pub use self::handler::InterruptStack;

/// Clear interrupts
#[inline(always)]
pub unsafe fn disable() {
    unsafe {
        asm!("msr daifset, #2");
    }
}

/// Set interrupts and halt
/// This will atomically wait for the next interrupt
/// Performing enable followed by halt is not guaranteed to be atomic, use this instead!
#[inline(always)]
pub unsafe fn enable_and_halt() {
    unsafe {
        crate::percpu::PercpuBlock::current().set_crumb(8, 0);
        asm!("wfi", "msr daifclr, #2", "nop");
    }
}

/// Idle spin (feature `idle_spin`): run with interrupts enabled for up to `ns` nanoseconds, polling for work, before the
/// caller halts. An interrupt that wakes something is handled normally (an IPI preempts into the new context); a
/// wake-up posted on the local list by a device interrupt ends the spin so the idle loop schedules it. Returns with
/// interrupts masked again, as the atomic `enable_and_halt` expects.
#[cfg(feature = "idle_spin")]
pub unsafe fn spin_idle(ns: u64) {
    unsafe {
        let (start, freq): (u64, u64);
        asm!("mrs {}, cntpct_el0", out(reg) start, options(nomem, nostack));
        asm!("mrs {}, cntfrq_el0", out(reg) freq, options(nomem, nostack));
        let ticks = ns * freq / 1_000_000_000;
        asm!("msr daifclr, #2");
        loop {
            for _ in 0..16 {
                asm!("nop");
            }
            if crate::context::switch::local_wakeup_pending() {
                break;
            }
            let now: u64;
            asm!("mrs {}, cntpct_el0", out(reg) now, options(nomem, nostack));
            if now.wrapping_sub(start) >= ticks {
                break;
            }
        }
        asm!("msr daifset, #2");
    }
}

/// Set interrupts and nop
/// This will enable interrupts and allow the IF flag to be processed
/// Simply enabling interrupts does not gurantee that they will trigger, use this instead!
#[inline(always)]
pub unsafe fn enable_and_nop() {
    unsafe {
        asm!("msr daifclr, #2", "nop");
    }
}

/// Halt instruction
#[inline(always)]
pub unsafe fn halt() {
    unsafe {
        asm!("wfi");
    }
}
