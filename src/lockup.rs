//! Lockup dump (old-tracker#36): when a CPU stops taking timer ticks, or one spins on a kernel lock for ~10 s,
//! NMI every other CPU, record each one's RIP / registers / stack frames / the lock it waits on, and save the text
//! (a) in a RAM page whose address is kept in battery-backed CMOS so the next boot can read it as
//! `/scheme/sys/lastlockup` after the TCO watchdog's warm reset, and (b) on the console / framebuffer.
//! Only x86_64 has a real implementation; other architectures get no-op stubs.

#[cfg(not(target_arch = "x86_64"))]
mod imp {
    pub fn beat(_token: &mut crate::sync::CleanLockToken) {}
    pub fn spin_tick(_lock: usize) {}
    pub fn init() {}
    pub fn last() -> alloc::vec::Vec<u8> {
        alloc::vec::Vec::new()
    }
}

#[cfg(target_arch = "x86_64")]
mod imp {
    use crate::memory::RmmArch as _;
    use alloc::vec::Vec;
    use core::{
        cell::UnsafeCell,
        fmt::Write,
        sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    };

    const MAX_CPUS: usize = 16;
    const FRAMES: usize = 14;
    const STALL_NS: u128 = 10_000_000_000;
    const BUF_LEN: usize = 6144;
    const MAGIC: u64 = 0x4c4f_434b_5550_3031; // "LOCKUP01"

    /// One cache line per CPU: these are written from every CPU's hot paths, and must neither share lines with each
    /// other nor (by being plain owner-only stores) take locked bus cycles. (#36: the first version's `lock xadd` in
    /// every spin iteration may have changed the timing of the freeze it was meant to catch.)
    #[repr(align(64))]
    struct Pad<T>(T);
    impl<T> core::ops::Deref for Pad<T> {
        type Target = T;
        fn deref(&self) -> &T {
            &self.0
        }
    }
    static BEAT_NS: [Pad<AtomicU64>; MAX_CPUS] = [const { Pad(AtomicU64::new(0)) }; MAX_CPUS];
    // spin wait tracking: lock address, first tsc of this wait, last tsc a spin_tick saw
    static W_ADDR: [Pad<AtomicUsize>; MAX_CPUS] = [const { Pad(AtomicUsize::new(0)) }; MAX_CPUS];
    static W_START: [Pad<AtomicU64>; MAX_CPUS] = [const { Pad(AtomicU64::new(0)) }; MAX_CPUS];
    static W_LAST: [Pad<AtomicU64>; MAX_CPUS] = [const { Pad(AtomicU64::new(0)) }; MAX_CPUS];
    static SPINS: [Pad<AtomicU64>; MAX_CPUS] = [const { Pad(AtomicU64::new(0)) }; MAX_CPUS];
    // tsc calibration (ticks per millisecond), 0 = unknown
    static TSC_PER_MS: AtomicU64 = AtomicU64::new(0);
    static CAL_TSC: AtomicU64 = AtomicU64::new(0);
    static CAL_NS: AtomicU64 = AtomicU64::new(0);

    // PMU NMI watchdog (works with interrupts off, unlike the tick-driven detector)
    static BEAT_TSC: [Pad<AtomicU64>; MAX_CPUS] = [const { Pad(AtomicU64::new(0)) }; MAX_CPUS];
    static PMU_ARMED: [Pad<AtomicBool>; MAX_CPUS] = [const { Pad(AtomicBool::new(false)) }; MAX_CPUS];
    static OWN_RIP: [Pad<AtomicUsize>; MAX_CPUS] = [const { Pad(AtomicUsize::new(0)) }; MAX_CPUS];
    static OWN_RSP: [Pad<AtomicUsize>; MAX_CPUS] = [const { Pad(AtomicUsize::new(0)) }; MAX_CPUS];
    static OWN_FL: [Pad<AtomicUsize>; MAX_CPUS] = [const { Pad(AtomicUsize::new(0)) }; MAX_CPUS];
    static PMU_FIRES: AtomicU64 = AtomicU64::new(0);
    const PMU_STALL_MS: u64 = 6000;

    static REPORTING: AtomicBool = AtomicBool::new(false);
    static NMI_WANTED: AtomicBool = AtomicBool::new(false);
    static LAST_REPORT_NS: AtomicU64 = AtomicU64::new(0);

    #[derive(Clone, Copy)]
    struct Slot {
        valid: bool,
        rip: usize,
        rsp: usize,
        cs: usize,
        rflags: usize,
        n: usize,
        frames: [usize; FRAMES],
    }
    const EMPTY: Slot = Slot { valid: false, rip: 0, rsp: 0, cs: 0, rflags: 0, n: 0, frames: [0; FRAMES] };
    struct Slots(UnsafeCell<[Slot; MAX_CPUS]>);
    unsafe impl Sync for Slots {}
    static SLOTS: Slots = Slots(UnsafeCell::new([EMPTY; MAX_CPUS]));

    struct Buf(UnsafeCell<([u8; BUF_LEN], usize)>);
    unsafe impl Sync for Buf {}
    static BUF: Buf = Buf(UnsafeCell::new(([0; BUF_LEN], 0)));
    impl Write for BufW {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let b = unsafe { &mut *BUF.0.get() };
            for &c in s.as_bytes() {
                if b.1 < BUF_LEN {
                    b.0[b.1] = c;
                    b.1 += 1;
                }
            }
            Ok(())
        }
    }
    struct BufW;

    /// Physical address of the page reserved for the dump (0 = none).
    static PAGE_PHYS: AtomicUsize = AtomicUsize::new(0);
    static LAST: spin::Mutex<Vec<u8>> = spin::Mutex::new(Vec::new());

    #[inline(always)]
    fn tsc() -> u64 {
        unsafe { core::arch::x86_64::_rdtsc() }
    }

    fn cpu() -> usize {
        crate::cpu_id().get() as usize % MAX_CPUS
    }

    /// Called from every CPU's timer tick (with its monotonic time in ns).
    pub fn beat(token: &mut crate::sync::CleanLockToken) {
        // Only the first ticks read the (MMIO) HPET to calibrate the TSC; afterwards time comes from the TSC.
        let per_ms = TSC_PER_MS.load(Ordering::Relaxed);
        let now_ns = if per_ms == 0 {
            crate::time::monotonic(token)
        } else {
            let dt = tsc().saturating_sub(CAL_TSC.load(Ordering::Relaxed)) as u128;
            CAL_NS.load(Ordering::Relaxed) as u128 + dt * 1_000_000 / per_ms as u128
        };
        beat_ns(now_ns);
    }

    fn beat_ns(now_ns: u128) {
        let me = cpu();
        BEAT_NS[me].store(now_ns as u64, Ordering::Relaxed);
        BEAT_TSC[me].store(tsc(), Ordering::Relaxed);
        if !PMU_ARMED[me].load(Ordering::Relaxed) && TSC_PER_MS.load(Ordering::Relaxed) != 0 {
            PMU_ARMED[me].store(true, Ordering::Relaxed);
            pmu_arm();
        }
        // calibrate the TSC against the monotonic clock once
        if TSC_PER_MS.load(Ordering::Relaxed) == 0 {
            let (t, n) = (tsc(), now_ns as u64);
            let (t0, n0) = (CAL_TSC.load(Ordering::Relaxed), CAL_NS.load(Ordering::Relaxed));
            if t0 == 0 {
                CAL_TSC.store(t, Ordering::Relaxed);
                CAL_NS.store(n, Ordering::Relaxed);
            } else if n > n0 + 200_000_000 {
                TSC_PER_MS.store(((t - t0) / ((n - n0) / 1_000_000)).max(1), Ordering::Relaxed);
            }
        }
        // only one CPU needs to watch the others, but any may
        if me == 0 || now_ns as u64 % 7 == 0 {
            let cpus = (crate::cpu_count() as usize).min(MAX_CPUS);
            for c in 0..cpus {
                let b = BEAT_NS[c].load(Ordering::Relaxed) as u128;
                if b != 0 && now_ns > b + STALL_NS {
                    report(now_ns, format_args!("cpu {c} took no timer tick for {} s", (now_ns - b) / 1_000_000_000));
                    return;
                }
            }
        }
    }

    /// Called from the spin loops of the kernel locks. Reports once a CPU has waited ~10 s for one lock.
    #[inline]
    pub fn spin_tick(lock: usize) {
        // sw1 (#36): spin hook disabled for ctl-like timing; heartbeat/dump stay.
        if true {
            return;
        }
        let me = cpu();
        // owner-only counter: plain load/store (no locked RMW) and a rare check
        let n = SPINS[me].load(Ordering::Relaxed).wrapping_add(1);
        SPINS[me].store(n, Ordering::Relaxed);
        if n & 0xf_ffff != 0 {
            return;
        }
        let per_ms = TSC_PER_MS.load(Ordering::Relaxed);
        if per_ms == 0 {
            return;
        }
        let now = tsc();
        let gap = per_ms * 1000; // a spin_tick gap of 1 s means a new wait
        if W_ADDR[me].load(Ordering::Relaxed) != lock || now > W_LAST[me].load(Ordering::Relaxed) + gap {
            W_ADDR[me].store(lock, Ordering::Relaxed);
            W_START[me].store(now, Ordering::Relaxed);
        }
        W_LAST[me].store(now, Ordering::Relaxed);
        if now > W_START[me].load(Ordering::Relaxed) + per_ms * 10_000 {
            let ns = (BEAT_NS[me].load(Ordering::Relaxed) as u128).max(1);
            report(ns, format_args!("cpu {me} waited 10 s for lock {lock:#x}"));
            W_START[me].store(now, Ordering::Relaxed);
        }
    }

    fn walk(rbp: usize, rsp: usize, out: &mut [usize; FRAMES]) -> usize {
        let mut n = 0;
        let mut bp = rbp;
        while n < FRAMES {
            if bp < 0xffff_8000_0000_0000 || bp & 7 != 0 || bp < rsp || bp > rsp + 0x4000 {
                break;
            }
            let ret = unsafe { core::ptr::read_volatile((bp + 8) as *const usize) };
            let next = unsafe { core::ptr::read_volatile(bp as *const usize) };
            if ret < 0xffff_8000_0000_0000 {
                break;
            }
            out[n] = ret;
            n += 1;
            if next <= bp {
                break;
            }
            bp = next;
        }
        n
    }

    const MSR_PERFEVTSEL0: u32 = 0x186;
    const MSR_PMC0: u32 = 0xC1;
    const MSR_GLOBAL_STATUS: u32 = 0x38E;
    const MSR_GLOBAL_CTRL: u32 = 0x38F;
    const MSR_GLOBAL_OVF_CTRL: u32 = 0x390;

    /// Nominal NMI interval per busy CPU, in ms of unhalted core cycles (TSC rate ~ core rate on this CPU).
    const PMU_PERIOD_MS: u64 = 5000;
    const MSR_A_PMC0: u32 = 0x4C1;
    const MSR_PERF_CAPABILITIES: u32 = 0x345;
    /// PMCs take full-width (48-bit) writes at MSR_A_PMC0 (perf capabilities bit 13); else only 31-bit periods fit.
    static PMU_FULL_WIDTH: AtomicBool = AtomicBool::new(false);

    fn pmu_period() -> u64 {
        let p = TSC_PER_MS.load(Ordering::Relaxed) * PMU_PERIOD_MS;
        if PMU_FULL_WIDTH.load(Ordering::Relaxed) { p.min(0x7fff_ffff_0000) } else { p.min(0x7fff_0000) }
    }

    unsafe fn pmu_reload() {
        let v = (0u64.wrapping_sub(pmu_period())) & 0xffff_ffff_ffff;
        unsafe {
            if PMU_FULL_WIDTH.load(Ordering::Relaxed) {
                x86::msr::wrmsr(MSR_A_PMC0, v);
            } else {
                x86::msr::wrmsr(MSR_PMC0, v);
            }
        }
    }

    /// Program PMC0 to count unhalted core cycles and raise an NMI on overflow (this CPU only).
    fn pmu_arm() {
        use core::arch::x86_64::__cpuid;
        let r = unsafe { __cpuid(0xa) };
        let (ver, counters) = (r.eax & 0xff, (r.eax >> 8) & 0xff);
        if ver < 2 || counters < 1 {
            return;
        }
        // PDCM (cpuid.1:ecx[15]) says IA32_PERF_CAPABILITIES exists
        if unsafe { __cpuid(1) }.ecx & (1 << 15) != 0 && unsafe { x86::msr::rdmsr(MSR_PERF_CAPABILITIES) } & (1 << 13) != 0 {
            PMU_FULL_WIDTH.store(true, Ordering::Relaxed);
        }
        unsafe {
            x86::msr::wrmsr(MSR_GLOBAL_CTRL, 0);
            x86::msr::wrmsr(MSR_PERFEVTSEL0, 0);
            pmu_reload();
            x86::msr::wrmsr(MSR_PERFEVTSEL0, 0x3c | (1 << 16) | (1 << 17) | (1 << 20) | (1 << 22));
            crate::arch::device::local_apic::the_local_apic().set_lvt_perf(0x400);
            x86::msr::wrmsr(MSR_GLOBAL_CTRL, 1);
        }
        static LOGGED: AtomicBool = AtomicBool::new(false);
        if !LOGGED.swap(true, Ordering::Relaxed) {
            println!(
                "lockup: PMU NMI watchdog armed: full-width PMC writes {}, period {} ms of unhalted cycles",
                PMU_FULL_WIDTH.load(Ordering::Relaxed),
                pmu_period() / TSC_PER_MS.load(Ordering::Relaxed).max(1)
            );
        }
    }

    /// NMI handler hook: returns true when the NMI was ours (the reporter asked for it, or the PMU watchdog fired).
    pub unsafe fn nmi(stack: &crate::arch::interrupt::InterruptStack) -> bool {
        let me = cpu();
        let mut pmu = false;
        if PMU_ARMED[me].load(Ordering::Relaxed) {
            unsafe {
                if x86::msr::rdmsr(MSR_GLOBAL_STATUS) & 1 != 0 {
                    pmu = true;
                    x86::msr::wrmsr(MSR_GLOBAL_OVF_CTRL, 1);
                    pmu_reload();
                    crate::arch::device::local_apic::the_local_apic().set_lvt_perf(0x400);
                }
            }
        }
        if NMI_WANTED.load(Ordering::Acquire) {
            let mut s = EMPTY;
            s.rip = stack.iret.rip;
            s.rsp = stack.iret.rsp;
            s.cs = stack.iret.cs;
            s.rflags = stack.iret.rflags;
            s.n = walk(stack.preserved.rbp, stack.iret.rsp.min(stack.preserved.rbp), &mut s.frames);
            s.valid = true;
            unsafe { (*SLOTS.0.get())[me] = s };
            return true;
        }
        if !pmu {
            return false;
        }
        PMU_FIRES.fetch_add(1, Ordering::Relaxed);
        let per_ms = TSC_PER_MS.load(Ordering::Relaxed).max(1);
        let now = tsc();
        let cpus = (crate::cpu_count() as usize).min(MAX_CPUS);
        for c in 0..cpus {
            let b = BEAT_TSC[c].load(Ordering::Relaxed);
            if b != 0 && now > b + per_ms * PMU_STALL_MS {
                OWN_RIP[me].store(stack.iret.rip, Ordering::Relaxed);
                OWN_RSP[me].store(stack.iret.rsp, Ordering::Relaxed);
                OWN_FL[me].store(stack.iret.rflags, Ordering::Relaxed);
                let ns = CAL_NS.load(Ordering::Relaxed) as u128
                    + now.saturating_sub(CAL_TSC.load(Ordering::Relaxed)) as u128 * 1_000_000 / per_ms as u128;
                report(ns, format_args!("PMU NMI watchdog (period {} ms, full-width {}): cpu {c} took no timer tick for {} ms (seen on cpu {me})", pmu_period() / per_ms, PMU_FULL_WIDTH.load(Ordering::Relaxed), (now - b) / per_ms));
                break;
            }
        }
        true
    }

    fn send_nmi_to_others() {
        use crate::arch::device::local_apic::the_local_apic;
        let icr = (3u64 << 18) | (1 << 14) | (0b100 << 8);
        unsafe { the_local_apic().set_icr(icr) };
    }

    fn cmos_write(idx: u8, val: u8) {
        unsafe {
            x86::io::outb(0x70, idx | 0x80);
            x86::io::outb(0x71, val);
        }
    }
    fn cmos_read(idx: u8) -> u8 {
        unsafe {
            x86::io::outb(0x70, idx | 0x80);
            x86::io::inb(0x71)
        }
    }
    const CMOS_BASE: u8 = 0x50; // 8 bytes: 2 magic + 5 phys address (>>12, 40 bits) + checksum
    // Compact record of the report in CMOS 0x40..0x4f + 0x58..0x7f (the 0x50..0x57 pointer is above): the RAM page
    // may not survive the firmware, the battery-backed CMOS does. Layout from 0x58: magic 'C','K', reporter cpu,
    // stalled/waiting cpu (0xff = lock wait), then 4 cpus x (rip, 2 frames) as low 32 bits (kernel text is
    // 0xffffffff8xxxxxxx), then the waited lock address (low 32 bits), checksum at 0x7f.
    const CMOS_COMPACT: u8 = 0x58;

    fn page_virt() -> Option<*mut u8> {
        let p = PAGE_PHYS.load(Ordering::Relaxed);
        if p == 0 {
            return None;
        }
        Some(crate::memory::RmmA::phys_to_virt(rmm::PhysicalAddress::new(p)).data() as *mut u8)
    }

    pub fn report(now_ns: u128, why: core::fmt::Arguments) {
        if REPORTING.swap(true, Ordering::AcqRel) {
            return;
        }
        let last = LAST_REPORT_NS.load(Ordering::Relaxed) as u128;
        if last != 0 && now_ns < last + 60_000_000_000 {
            REPORTING.store(false, Ordering::Release);
            return;
        }
        LAST_REPORT_NS.store(now_ns as u64, Ordering::Relaxed);
        let me = cpu();
        let cpus = (crate::cpu_count() as usize).min(MAX_CPUS);
        unsafe {
            for s in (*SLOTS.0.get()).iter_mut() {
                s.valid = false;
            }
            (*BUF.0.get()).1 = 0;
        }
        NMI_WANTED.store(true, Ordering::Release);
        send_nmi_to_others();
        // own state: a frame-pointer walk from here
        let mut s = EMPTY;
        let rbp: usize;
        let rsp: usize;
        unsafe { core::arch::asm!("mov {}, rbp", "mov {}, rsp", out(reg) rbp, out(reg) rsp) };
        s.n = walk(rbp, rsp, &mut s.frames);
        s.rsp = rsp;
        if OWN_RIP[me].load(Ordering::Relaxed) != 0 {
            // called from the NMI watchdog: use the interrupted state, not this frame
            s.rip = OWN_RIP[me].swap(0, Ordering::Relaxed);
            s.rsp = OWN_RSP[me].load(Ordering::Relaxed);
            s.rflags = OWN_FL[me].load(Ordering::Relaxed);
            s.n = 0;
        }
        s.valid = true;
        unsafe { (*SLOTS.0.get())[me] = s };
        // wait for the others (~300 ms)
        let per_ms = TSC_PER_MS.load(Ordering::Relaxed).max(1_000_000);
        let end = tsc() + per_ms * 300;
        while tsc() < end && (0..cpus).any(|c| !unsafe { (*SLOTS.0.get())[c].valid }) {
            core::hint::spin_loop();
        }
        NMI_WANTED.store(false, Ordering::Release);

        let mut w = BufW;
        let _ = writeln!(w, "LOCKUP at {} s: {}  (reporter cpu {me}, {cpus} cpus)", now_ns / 1_000_000_000, why);
        for c in 0..cpus {
            let sl = unsafe { (*SLOTS.0.get())[c] };
            let wl = W_ADDR[c].load(Ordering::Relaxed);
            let wage = (tsc().saturating_sub(W_LAST[c].load(Ordering::Relaxed))) / per_ms;
            let beat = BEAT_NS[c].load(Ordering::Relaxed) as u128;
            let _ = write!(
                w,
                "cpu {c}: beat {} s ago, {}",
                now_ns.saturating_sub(beat) / 1_000_000_000,
                if sl.valid { "" } else { "NO NMI REPLY " }
            );
            if sl.valid && (c != me || sl.rip != 0) {
                let _ = write!(w, "rip {:#x} rsp {:#x} cs {:#x} fl {:#x} ifl {} ", sl.rip, sl.rsp, sl.cs, sl.rflags, (sl.rflags >> 9) & 1);
            }
            if wl != 0 && wage < 4000 {
                let _ = write!(w, "spin-wait lock {wl:#x} ");
            }
            let _ = write!(w, "bt");
            for i in 0..sl.n {
                let _ = write!(w, " {:#x}", sl.frames[i]);
            }
            let _ = writeln!(w);
        }
        let _ = writeln!(w, "(addr2line against the kernel.sym of this build)");
        let (buf, len) = unsafe { (&(*BUF.0.get()).0, (*BUF.0.get()).1) };

        // (a0) compact record in CMOS
        {
            let mut rec = [0u8; 0x27]; // 0x58..0x7e
            rec[0] = 0x43;
            rec[1] = me as u8;
            let mut o = 2;
            for c in 0..4.min(cpus) {
                let sl = unsafe { (*SLOTS.0.get())[c] };
                let words = [sl.rip as u32, sl.frames[0] as u32];
                for w in words {
                    rec[o..o + 4].copy_from_slice(&w.to_le_bytes());
                    o += 4;
                }
            }
            // only a wait that was still going on (last spin_tick < 2 s ago) names the lock
            let fresh = tsc().saturating_sub(W_LAST[me].load(Ordering::Relaxed)) / TSC_PER_MS.load(Ordering::Relaxed).max(1) < 4000;
            let lockaddr = if fresh { W_ADDR[me].load(Ordering::Relaxed) as u32 } else { 0 };
            rec[o..o + 4].copy_from_slice(&lockaddr.to_le_bytes());
            let csum = rec.iter().fold(0x5au8, |a, b| a ^ b);
            for (i, b) in rec.iter().enumerate() {
                cmos_write(CMOS_COMPACT + i as u8, *b);
            }
            cmos_write(0x7f, csum);
        }
        // (a) RAM page + CMOS pointer, before anything that may block
        if let Some(v) = page_virt() {
            unsafe {
                let hdr = [MAGIC.to_le_bytes(), (len as u64).to_le_bytes()];
                core::ptr::copy_nonoverlapping(hdr[0].as_ptr(), v, 8);
                core::ptr::copy_nonoverlapping(hdr[1].as_ptr(), v.add(8), 8);
                core::ptr::copy_nonoverlapping(buf.as_ptr(), v.add(16), len.min(4096 - 16));
            }
            let p = (PAGE_PHYS.load(Ordering::Relaxed) >> 12) as u64;
            let mut bytes = [0u8; 8];
            bytes[0] = 0x4c;
            bytes[1] = 0x55;
            for i in 0..5 {
                bytes[2 + i] = (p >> (8 * i)) as u8;
            }
            bytes[7] = bytes[..7].iter().fold(0x5au8, |a, b| a ^ b);
            for (i, b) in bytes.iter().enumerate() {
                cmos_write(CMOS_BASE + i as u8, *b);
            }
            let rb: [u8; 8] = core::array::from_fn(|i| cmos_read(CMOS_BASE + i as u8));
            println!("lockup: saved page {:#x} len {len}, cmos now {:02x?}", PAGE_PHYS.load(Ordering::Relaxed), rb);
        }
        // (b) console + framebuffer; the console locks may be what is stuck, so break them
        unsafe {
            crate::log::LOG.force_unlock();
            crate::devices::graphical_debug::DEBUG_DISPLAY.force_unlock();
        }
        if let Ok(text) = core::str::from_utf8(&buf[..len]) {
            for l in text.lines() {
                println!("{l}");
            }
        }
        REPORTING.store(false, Ordering::Release);
    }

    /// Boot: read back the dump of the previous run (if the CMOS pointer and the page are intact), then reserve a
    /// fresh page for this run's dump. Called once, after the frame allocator works.
    pub fn init() {
        let mut b = [0u8; 8];
        for (i, x) in b.iter_mut().enumerate() {
            *x = cmos_read(CMOS_BASE + i as u8);
        }
        println!("lockup: cmos {:02x?}", b);
        {
            let mut rec = [0u8; 0x27];
            for (i, x) in rec.iter_mut().enumerate() {
                *x = cmos_read(CMOS_COMPACT + i as u8);
            }
            let csum = rec.iter().fold(0x5au8, |a, b| a ^ b);
            if rec[0] == 0x43 && csum == cmos_read(0x7f) {
                let mut t = alloc::string::String::new();
                let _ = write!(t, "previous run LOCKUP (compact record from CMOS): reporter cpu {}\n", rec[1]);
                let mut o = 2;
                for c in 0..4 {
                    let w = |o: usize| u32::from_le_bytes([rec[o], rec[o + 1], rec[o + 2], rec[o + 3]]);
                    let _ = write!(t, "cpu {c}: rip 0xffffffff{:08x} bt 0xffffffff{:08x}\n", w(o), w(o + 4));
                    o += 8;
                }
                let lock = u32::from_le_bytes([rec[o], rec[o + 1], rec[o + 2], rec[o + 3]]);
                let _ = write!(t, "reporter waited for lock {:#x}\n(addresses are the low 32 bits; addr2line against the kernel.sym of that build)\n", lock);
                print!("{}", t);
                LAST.lock().extend_from_slice(t.as_bytes());
                for i in 0..0x27 {
                    cmos_write(CMOS_COMPACT + i as u8, 0);
                }
                cmos_write(0x7f, 0);
            }
        }
        if b[0] == 0x4c && b[1] == 0x55 && b[7] == b[..7].iter().fold(0x5au8, |a, x| a ^ x) {
            let mut p = 0usize;
            for i in 0..5 {
                p |= (b[2 + i] as usize) << (8 * i);
            }
            let phys = p << 12;
            let v = crate::memory::RmmA::phys_to_virt(rmm::PhysicalAddress::new(phys)).data() as *const u8;
            unsafe {
                let magic = u64::from_le_bytes(core::slice::from_raw_parts(v, 8).try_into().unwrap());
                let len = u64::from_le_bytes(core::slice::from_raw_parts(v.add(8), 8).try_into().unwrap()) as usize;
                if magic == MAGIC && len > 0 && len <= 4096 - 16 {
                    LAST.lock().extend_from_slice(core::slice::from_raw_parts(v.add(16), len));
                    println!("lockup: previous run left a lockup dump ({len} B), see /scheme/sys/lastlockup");
                }
            }
            for i in 0..8 {
                cmos_write(CMOS_BASE + i, 0);
            }
        }
        if let Some(frame) = crate::memory::allocate_frame(true) {
            PAGE_PHYS.store(frame.base().data(), Ordering::Relaxed);
            println!("lockup: dump page at {:#x}", frame.base().data());
        }
    }

    pub fn last() -> Vec<u8> {
        LAST.lock().clone()
    }
}

pub use imp::*;
