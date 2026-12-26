//! `/scheme/sys/cpufreq`: Tegra194 (Carmel) CPU frequency request and feedback, READ ONLY build.
//!
//! Facts (mainline `tegra194-cpufreq.c`): per-core request register `s3_0_c15_c0_4` (the NDIV value,
//! 12.8 MHz per step on the Xavier NX), per-core read-only feedback register `s3_0_c15_c0_5`
//! (bits 31:0 = 408 MHz reference counter, bits 63:32 = core clock counter). Both are implementation
//! defined registers; on any CPU other than Carmel, or if EL2 left a trap set, an access is an
//! UNDEFINED exception. Hence:
//!
//! * the node only exists with the cargo feature `tegra194_ndiv_ro`;
//! * MIDR must say NVIDIA Carmel and CurrentEL must be EL1, otherwise nothing is accessed (EPERM);
//! * nothing happens at boot: the first access is one read of this node, on the CPU the reader runs
//!   on, and the line "about to read" is logged right before the `mrs`;
//! * the write path (`/scheme/sys/cpufreq_set`, root only) exists only with the further cargo feature
//!   `tegra194_ndiv_write`; see `control` below for its limits.
//!
//! The reader pins itself to the CPU it wants to look at; the reply names the CPU it ran on.

use alloc::{format, vec::Vec};
use core::arch::asm;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use crate::{
    sync::CleanLockToken,
    syscall::error::{Error, Result, EPERM},
};

const MAX_CPUS: usize = 16;
const UNSET: u64 = u64::MAX;
const REF_MHZ: u64 = 408;

static FIRST_DONE: AtomicBool = AtomicBool::new(false);
/// The request register as first read on each logical CPU (the firmware's value).
static INIT: [AtomicU64; MAX_CPUS] = [const { AtomicU64::new(UNSET) }; MAX_CPUS];

#[inline(always)]
fn midr() -> u64 {
    let v: u64;
    unsafe { asm!("mrs {}, midr_el1", out(reg) v, options(nomem, nostack)) };
    v
}

pub fn resource(_token: &mut CleanLockToken) -> Result<Vec<u8>> {
    let midr = midr();
    let el: u64;
    let pfr0: u64;
    unsafe {
        asm!("mrs {}, CurrentEL", out(reg) el, options(nomem, nostack));
        asm!("mrs {}, id_aa64pfr0_el1", out(reg) pfr0, options(nomem, nostack));
    }
    let el = (el >> 2) & 3;
    let el2_present = (pfr0 >> 8) & 0xf;
    // NVIDIA (0x4e), part 0x004 (Carmel).
    if (midr >> 24) != 0x4e || ((midr >> 4) & 0xfff) != 0x004 {
        warn!("cpufreq: MIDR {:#x} is not Carmel, no access", midr);
        return Err(Error::new(EPERM));
    }
    if el != 1 {
        warn!("cpufreq: running at EL{el}, no access");
        return Err(Error::new(EPERM));
    }

    // Interrupts masked so that the CPU id, the register reads and the busy wait are on one CPU.
    let daif: u64;
    unsafe {
        asm!("mrs {}, daif", out(reg) daif, options(nomem, nostack));
        asm!("msr daifset, #2", options(nomem, nostack));
    }
    let cpu = crate::cpu_id().get() as usize;
    let first_global = !FIRST_DONE.load(Ordering::Acquire);
    if first_global {
        // Right before the first access: this line is the last thing seen if the mrs traps.
        warn!(
            "cpufreq: FIRST ACCESS: about to read s3_0_c15_c0_4 / s3_0_c15_c0_5 on logical cpu {cpu} (CurrentEL=EL{el}, ID_AA64PFR0.EL2={el2_present}, MIDR={midr:#x})"
        );
    }
    let (req, fb0): (u64, u64);
    unsafe {
        asm!("mrs {}, s3_0_c15_c0_4", out(reg) req, options(nomem, nostack));
        asm!("mrs {}, s3_0_c15_c0_5", out(reg) fb0, options(nomem, nostack));
    }
    FIRST_DONE.store(true, Ordering::Release);

    // ~200 us window (the mainline driver wants at least 16000 reference ticks, ~39 us).
    let (t0, freq): (u64, u64);
    unsafe {
        asm!("mrs {}, cntvct_el0", out(reg) t0, options(nomem, nostack));
        asm!("mrs {}, cntfrq_el0", out(reg) freq, options(nomem, nostack));
    }
    let ticks = freq / 5000;
    loop {
        let now: u64;
        unsafe { asm!("mrs {}, cntvct_el0", out(reg) now, options(nomem, nostack)) };
        if now.wrapping_sub(t0) >= ticks {
            break;
        }
    }
    let fb1: u64;
    unsafe {
        asm!("mrs {}, s3_0_c15_c0_5", out(reg) fb1, options(nomem, nostack));
        asm!("msr daif, {}", in(reg) daif, options(nomem, nostack));
    }

    let mpidr: u64;
    unsafe { asm!("mrs {}, mpidr_el1", out(reg) mpidr, options(nomem, nostack)) };

    let init = if cpu < MAX_CPUS {
        match INIT[cpu].compare_exchange(UNSET, req, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => {
                warn!(
                    "cpufreq: cpu {cpu} (MPIDR {:#x}) request register at first access: {req:#x} (ndiv {} = {} MHz at 12.8 MHz/step), feedback {fb0:#x}",
                    mpidr & 0xff_ffff,
                    req & 0x1ff,
                    (req & 0x1ff) * 128 / 10
                );
                req
            }
            Err(old) => old,
        }
    } else {
        UNSET
    };

    let dref = (fb1 as u32).wrapping_sub(fb0 as u32) as u64;
    let dcore = ((fb1 >> 32) as u32).wrapping_sub((fb0 >> 32) as u32) as u64;
    let mhz = if dref != 0 { dcore * REF_MHZ / dref } else { 0 };

    Ok(format!(
        "cpu={cpu} mpidr={:#x} midr={midr:#x} el={el} req={req:#x} ndiv={} init={init:#x} fb0={fb0:#x} fb1={fb1:#x} dref={dref} dcore={dcore} mhz={mhz}\n",
        mpidr & 0xff_ffff,
        req & 0x1ff
    )
    .into_bytes())
}

// ---- write path (feature tegra194_ndiv_write, off by default) ----
//
// Writes (root only, `echo ... > /scheme/sys/cpufreq_set`):
//   limits <min> <max>      set the permitted NDIV range (from MRQ_CPU_NDIV_LIMITS); only ever narrows
//   cpu <logical> ndiv <n>  request NDIV <n> on logical CPU <logical>; the writer must be running on it
//
// Limits enforced here, in the kernel: 9 <= ndiv <= 149 always; inside the narrowed range; never above
// the CPU's own value at its first access (the firmware's request, `INIT`), so this can only lower
// below the firmware's rate or restore it; at most one accepted write per CPU per 50 ms; refused when
// the register holds any bit above bit 8 (fields not understood); refused until the read node has been
// read once on this boot (the first, logged access is always a read). Every write is logged.

#[cfg(feature = "tegra194_ndiv_write")]
pub use write::control;

#[cfg(feature = "tegra194_ndiv_write")]
mod write {
    use super::*;
    use crate::syscall::error::{EAGAIN, EINVAL};

    const ABS_MIN: u64 = 9;
    const ABS_MAX: u64 = 149;
    const MIN_INTERVAL_MS: u64 = 50;

    static LIM_MIN: AtomicU64 = AtomicU64::new(ABS_MIN);
    static LIM_MAX: AtomicU64 = AtomicU64::new(ABS_MAX);
    static LAST: [AtomicU64; MAX_CPUS] = [const { AtomicU64::new(0) }; MAX_CPUS];

    fn reject(code: i32, why: &str) -> Result<usize> {
        warn!("cpufreq: write refused: {why}");
        Err(Error::new(code))
    }

    pub fn control(arg: &[u8], _token: &mut CleanLockToken) -> Result<usize> {
        let Ok(text) = core::str::from_utf8(arg) else { return reject(EINVAL, "not text") };
        let words: Vec<&str> = text.split_whitespace().collect();
        let num = |w: &str| w.parse::<u64>().ok();
        match words.as_slice() {
            ["limits", a, b] => {
                let (Some(a), Some(b)) = (num(a), num(b)) else { return reject(EINVAL, "limits: not numbers") };
                let (cur_min, cur_max) = (LIM_MIN.load(Ordering::Acquire), LIM_MAX.load(Ordering::Acquire));
                if a > b || a < cur_min || b > cur_max || a < ABS_MIN || b > ABS_MAX {
                    return reject(EINVAL, &format!("limits {a}..{b} not inside the current {cur_min}..{cur_max}"));
                }
                LIM_MIN.store(a, Ordering::Release);
                LIM_MAX.store(b, Ordering::Release);
                warn!("cpufreq: ndiv limits now {a}..{b}");
                Ok(arg.len())
            }
            ["cpu", c, "ndiv", n] => {
                let (Some(want_cpu), Some(n)) = (num(c), num(n)) else { return reject(EINVAL, "cpu/ndiv: not numbers") };
                let want_cpu = want_cpu as usize;
                if n < ABS_MIN || n > ABS_MAX {
                    return reject(EINVAL, &format!("ndiv {n} outside {ABS_MIN}..{ABS_MAX}"));
                }
                let m = midr();
                let el: u64;
                unsafe { asm!("mrs {}, CurrentEL", out(reg) el, options(nomem, nostack)) };
                if (m >> 24) != 0x4e || ((m >> 4) & 0xfff) != 0x004 || ((el >> 2) & 3) != 1 {
                    return reject(EPERM, "not Carmel at EL1");
                }
                if !FIRST_DONE.load(Ordering::Acquire) {
                    return reject(EPERM, "read /scheme/sys/cpufreq once first");
                }
                let (lo, hi) = (LIM_MIN.load(Ordering::Acquire), LIM_MAX.load(Ordering::Acquire));
                if n < lo || n > hi {
                    return reject(EINVAL, &format!("ndiv {n} outside the range {lo}..{hi}"));
                }
                let daif: u64;
                unsafe {
                    asm!("mrs {}, daif", out(reg) daif, options(nomem, nostack));
                    asm!("msr daifset, #2", options(nomem, nostack));
                }
                let cpu = crate::cpu_id().get() as usize;
                let restore = || unsafe { asm!("msr daif, {}", in(reg) daif, options(nomem, nostack)) };
                if cpu != want_cpu || cpu >= MAX_CPUS {
                    restore();
                    return reject(EAGAIN, &format!("running on cpu {cpu}, asked for cpu {want_cpu}"));
                }
                let (now, freq): (u64, u64);
                unsafe {
                    asm!("mrs {}, cntvct_el0", out(reg) now, options(nomem, nostack));
                    asm!("mrs {}, cntfrq_el0", out(reg) freq, options(nomem, nostack));
                }
                let last = LAST[cpu].load(Ordering::Acquire);
                if last != 0 && now.wrapping_sub(last) < freq / 1000 * MIN_INTERVAL_MS {
                    restore();
                    return reject(EAGAIN, &format!("cpu {cpu}: less than {MIN_INTERVAL_MS} ms since the last write"));
                }
                let old: u64;
                unsafe { asm!("mrs {}, s3_0_c15_c0_4", out(reg) old, options(nomem, nostack)) };
                // First access of this CPU through this path: remember the firmware's value.
                let init = match INIT[cpu].compare_exchange(UNSET, old, Ordering::AcqRel, Ordering::Acquire) {
                    Ok(_) => old,
                    Err(v) => v,
                };
                if (old | init) & !0x1ff != 0 {
                    restore();
                    return reject(EPERM, &format!("cpu {cpu}: request register {old:#x} / init {init:#x} has bits above bit 8"));
                }
                if n > init & 0x1ff {
                    restore();
                    return reject(EINVAL, &format!("cpu {cpu}: ndiv {n} is above the firmware's {}", init & 0x1ff));
                }
                let back: u64;
                unsafe {
                    asm!("msr s3_0_c15_c0_4, {}", in(reg) n, options(nomem, nostack));
                    asm!("isb", options(nomem, nostack));
                    asm!("mrs {}, s3_0_c15_c0_4", out(reg) back, options(nomem, nostack));
                }
                LAST[cpu].store(now, Ordering::Release);
                restore();
                warn!("cpufreq: cpu {cpu}: request ndiv {} -> {n} (read back {back:#x}, firmware value {})", old & 0x1ff, init & 0x1ff);
                Ok(arg.len())
            }
            _ => reject(EINVAL, "syntax: 'limits <min> <max>' or 'cpu <n> ndiv <n>'"),
        }
    }
}
