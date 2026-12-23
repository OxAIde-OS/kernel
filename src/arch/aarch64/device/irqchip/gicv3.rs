use alloc::vec::Vec;
use core::{
    arch::asm,
    sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
};
use spin::Once;

use super::{gic::GicDistIf, InterruptController};
use crate::{
    dtb::{
        irqchip::{InterruptHandler, IrqCell, IrqDesc},
        translate_mmio_address, Fdt,
    },
    sync::CleanLockToken,
};
use syscall::{
    error::{Error, EINVAL},
    Result,
};

#[derive(Debug)]
pub struct GicV3 {
    pub gic_dist_if: GicDistIf,
    pub gic_cpu_if: GicV3CpuIf,
    pub gicrs: Vec<(usize, usize)>,
    //TODO: GICC, GICH, GICV?
    pub irq_range: (usize, usize),
}

impl GicV3 {
    pub fn new() -> Self {
        GicV3 {
            gic_dist_if: GicDistIf::default(),
            gic_cpu_if: GicV3CpuIf,
            gicrs: Vec::new(),
            irq_range: (0, 0),
        }
    }

    pub fn parse(&mut self, fdt: &Fdt) -> Result<()> {
        let Some(node) = fdt.all_compatible(&["arm,gic-v3"]).next() else {
            return Err(Error::new(EINVAL));
        };

        // Clear current registers
        //TODO: deinit?
        self.gic_dist_if.address = 0;
        self.gicrs.clear();

        // Get number of GICRs
        let gicrs = node
            .raw_property("#redistributor-regions")
            .and_then(|prop| prop.as_value::<u32>().ok())
            .unwrap_or(1);

        // reg: entry 0 = GICD, entries 1..=#redistributor-regions = GICR regions.
        let chunks = node.reg().unwrap();
        let mut entries = chunks.iter::<usize, usize>();
        if let Some(gicd) = entries.next()
            && let Ok(gicd) = gicd
            && let Some(addr) = translate_mmio_address(fdt, &node, &gicd)
        {
            self.gic_dist_if.address = crate::PHYS_OFFSET + addr;
        }
        for _ in 0..gicrs {
            if let Some(gicr) = entries.next()
                && let Ok(gicr) = gicr
            {
                self.gicrs
                    .push((translate_mmio_address(fdt, &node, &gicr).unwrap(), gicr.len));
            }
        }

        if self.gicrs.is_empty() && self.gic_dist_if.address != 0 {
            // No redistributor entries: keep the legacy distributor init this path always did
            // (then fail below, as before).
            let addr = self.gic_dist_if.address;
            unsafe { self.gic_dist_if.init(addr) };
        }

        if self.gic_dist_if.address == 0 || self.gicrs.is_empty() {
            Err(Error::new(EINVAL))
        } else {
            Ok(())
        }
    }
}

const GICD_CTLR: usize = 0x0000;
const GICD_TYPER: usize = 0x0004;
const GICD_IGROUPR: usize = 0x0080;
const GICD_ICENABLER: usize = 0x0180;
const GICD_IPRIORITYR: usize = 0x0400;
const GICD_ICFGR: usize = 0x0C00;
const GICD_IROUTER: usize = 0x6000;
const GICD_CTLR_ENABLE_G1: u32 = 1 << 0;
const GICD_CTLR_ENABLE_G1A: u32 = 1 << 1;
const GICD_CTLR_ARE_NS: u32 = 1 << 4;
const GICD_CTLR_RWP: u32 = 1 << 31;

const GICR_TYPER: usize = 0x0008;
const GICR_WAKER: usize = 0x0014;
const GICR_WAKER_PROCESSOR_SLEEP: u32 = 1 << 1;
const GICR_WAKER_CHILDREN_ASLEEP: u32 = 1 << 2;
const GICR_SGI_FRAME: usize = 0x10000;
const GICR_IGROUPR0: usize = 0x0080;
const GICR_ISENABLER0: usize = 0x0100;
const GICR_ICENABLER0: usize = 0x0180;
const GICR_ICPENDR0: usize = 0x0280;
const GICR_ICACTIVER0: usize = 0x0380;
const GICR_IPRIORITYR0: usize = 0x0400;

/// Affinity of the calling CPU as GICR_TYPER[63:32] / GICD_IROUTER encode it (Aff3.Aff2.Aff1.Aff0).
fn mpidr_affinity() -> u64 {
    let mpidr: u64;
    unsafe { asm!("mrs {}, mpidr_el1", out(reg) mpidr) };
    ((mpidr >> 8) & 0xff00_0000) | (mpidr & 0x00ff_ffff)
}

unsafe fn rd32(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}
unsafe fn wr32(addr: usize, val: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) }
}

impl GicV3 {
    fn gicd(&self, off: usize) -> usize {
        self.gic_dist_if.address + off
    }

    /// Wait until the distributor has applied the last register write (GICD_CTLR.RWP).
    unsafe fn dist_wait_rwp(&self) {
        unsafe {
            let mut n = 0u32;
            while rd32(self.gicd(GICD_CTLR)) & GICD_CTLR_RWP != 0 {
                n += 1;
                if n > 1_000_000 {
                    warn!("gicv3: GICD_CTLR.RWP stuck");
                    break;
                }
            }
        }
    }

    /// Distributor for affinity routing: all SPIs level, disabled, group 1, priority 0xa0,
    /// routed to the boot CPU; then enable group 1 with ARE_NS.
    unsafe fn dist_init(&mut self) {
        unsafe {
            wr32(self.gicd(GICD_CTLR), 0);
            self.dist_wait_rwp();

            let typer = rd32(self.gicd(GICD_TYPER));
            self.gic_dist_if.nirqs = (((typer & 0x1f) + 1) * 32).min(1020);
            self.gic_dist_if.ncpus = 1;
            info!(
                "gicv3: distributor {} IRQs, TYPER {:#x}",
                self.gic_dist_if.nirqs, typer
            );
            let nirqs = self.gic_dist_if.nirqs as usize;

            for irq in (32..nirqs).step_by(32) {
                wr32(self.gicd(GICD_ICENABLER + irq / 32 * 4), 0xffff_ffff);
                wr32(self.gicd(GICD_IGROUPR + irq / 32 * 4), 0xffff_ffff);
            }
            for irq in (32..nirqs).step_by(16) {
                wr32(self.gicd(GICD_ICFGR + irq / 16 * 4), 0);
            }
            for irq in (32..nirqs).step_by(4) {
                wr32(self.gicd(GICD_IPRIORITYR + irq), 0xa0a0_a0a0);
            }
            self.dist_wait_rwp();

            // Enable group 1 + affinity routing. The same value is valid for both the
            // secure-disabled (DS=1) and the non-secure view of GICD_CTLR.
            wr32(
                self.gicd(GICD_CTLR),
                GICD_CTLR_ARE_NS | GICD_CTLR_ENABLE_G1A | GICD_CTLR_ENABLE_G1,
            );
            self.dist_wait_rwp();

            // Route every SPI to the boot CPU (IROUTER is 64-bit; IRM = 0).
            let aff = mpidr_affinity();
            for irq in 32..nirqs {
                let reg = self.gicd(GICD_IROUTER + irq * 8);
                wr32(reg, aff as u32);
                wr32(reg + 4, (aff >> 32) as u32);
            }
        }
    }

    fn current_redist(&self) -> Option<usize> {
        current_redist()
    }

    fn sgi_write(&self, rd: usize, reg: usize, val: u32) {
        sgi_write(rd, reg, val)
    }

    fn redist_init_current(&self) -> bool {
        redist_init_current()
    }
}

/// Redistributor regions (physical base, length) of the native GICv3, set by `irq_init`.
static GICRS: Once<Vec<(usize, usize)>> = Once::new();
/// True once the native (DT, redistributor-based) GICv3 driver is active.
static NATIVE: AtomicBool = AtomicBool::new(false);
/// Physical address of the distributor (diagnostics).
#[cfg(feature = "tick_watch")]
static GICD_PHYS: AtomicUsize = AtomicUsize::new(0);

/// SGI routing: a CPU's `gic_target_mask` is a single bit (1 << n); `ROUTE[n]` is its affinity
/// (Aff3.Aff2.Aff1.Aff0). Eight CPUs at most.
const MAX_CPUS: usize = 8;
static ROUTE: [AtomicU64; MAX_CPUS] = [const { AtomicU64::new(0) }; MAX_CPUS];
static NEXT_BIT: AtomicUsize = AtomicUsize::new(0);

pub(crate) fn active() -> bool {
    NATIVE.load(Ordering::Acquire)
}

/// Virtual address of the redistributor RD frame whose affinity matches the calling CPU.
fn current_redist() -> Option<usize> {
    let want = mpidr_affinity();
    for &(phys, len) in GICRS.get()? {
        let base = crate::PHYS_OFFSET + phys;
        let mut off = 0usize;
        while off + GICR_SGI_FRAME + 0x10000 <= len {
            let rd = base + off;
            let (lo, hi) = unsafe { (rd32(rd + GICR_TYPER), rd32(rd + GICR_TYPER + 4)) };
            let typer = (hi as u64) << 32 | lo as u64;
            if typer >> 32 == want {
                return Some(rd);
            }
            if typer & (1 << 4) != 0 {
                break; // Last
            }
            // GICv3 frames are 2 x 64 KiB; with VLPIS (GICv4) two more frames follow.
            off += if typer & (1 << 1) != 0 { 0x40000 } else { 0x20000 };
        }
    }
    None
}

fn sgi_write(rd: usize, reg: usize, val: u32) {
    unsafe { wr32(rd + GICR_SGI_FRAME + reg, val) }
}

/// Wake this CPU's redistributor and put its SGIs/PPIs in a known state
/// (group 1, priority 0xa0, PPIs disabled, SGIs enabled for IPIs, nothing pending/active).
fn redist_init_current() -> bool {
    let Some(rd) = current_redist() else {
        return false;
    };
    unsafe {
        let waker = rd32(rd + GICR_WAKER);
        wr32(rd + GICR_WAKER, waker & !GICR_WAKER_PROCESSOR_SLEEP);
        let mut n = 0u32;
        while rd32(rd + GICR_WAKER) & GICR_WAKER_CHILDREN_ASLEEP != 0 {
            n += 1;
            if n > 1_000_000 {
                warn!("gicv3: redistributor ChildrenAsleep stuck");
                return false;
            }
        }
    }
    sgi_write(rd, GICR_ICENABLER0, 0xffff_ffff);
    sgi_write(rd, GICR_ICPENDR0, 0xffff_ffff);
    sgi_write(rd, GICR_ICACTIVER0, 0xffff_ffff);
    sgi_write(rd, GICR_IGROUPR0, 0xffff_ffff);
    for irq in (0..32).step_by(4) {
        sgi_write(rd, GICR_IPRIORITYR0 + irq, 0xa0a0_a0a0);
    }
    // SGIs 0..15 carry the IPIs.
    sgi_write(rd, GICR_ISENABLER0, 0xffff);
    info!("gicv3: redistributor at {:#x} awake (affinity {:#x})", rd, mpidr_affinity());
    true
}

/// Diagnostic (feature `tick_watch`): print the interrupt state of every redistributor and the
/// distributor's non-zero enable/pending/active words through the lock-free UART path.
#[cfg(feature = "tick_watch")]
pub(crate) fn dump_state_raw() {
    use super::super::serial::raw_print;
    const GICD_ISENABLER: usize = 0x100;
    const GICD_ISPENDR: usize = 0x200;
    const GICD_ISACTIVER: usize = 0x300;
    const GICR_ISPENDR0: usize = 0x200;
    const GICR_ISACTIVER0: usize = 0x300;
    let Some(regions) = GICRS.get() else { return };
    for &(phys, len) in regions {
        let base = crate::PHYS_OFFSET + phys;
        let mut off = 0usize;
        while off + GICR_SGI_FRAME + 0x10000 <= len {
            let rd = base + off;
            let (lo, hi) = unsafe { (rd32(rd + GICR_TYPER), rd32(rd + GICR_TYPER + 4)) };
            let typer = (hi as u64) << 32 | lo as u64;
            let sgi = rd + GICR_SGI_FRAME;
            unsafe {
                raw_print(format_args!(
                    "  gicr aff {:#x}: ISENABLER0={:#x} ISPENDR0={:#x} ISACTIVER0={:#x} WAKER={:#x}\n",
                    typer >> 32,
                    rd32(sgi + GICR_ISENABLER0),
                    rd32(sgi + GICR_ISPENDR0),
                    rd32(sgi + GICR_ISACTIVER0),
                    rd32(rd + GICR_WAKER)
                ));
            }
            if typer & (1 << 4) != 0 {
                break;
            }
            off += if typer & (1 << 1) != 0 { 0x40000 } else { 0x20000 };
        }
    }
    // GICD base is the one the BSP initialised (every CPU shares it).
    let gicd = crate::PHYS_OFFSET + GICD_PHYS.load(Ordering::Relaxed);
    if gicd != crate::PHYS_OFFSET {
        for w in 1..8usize {
            let (e, p, a) = unsafe {
                (
                    rd32(gicd + GICD_ISENABLER + w * 4),
                    rd32(gicd + GICD_ISPENDR + w * 4),
                    rd32(gicd + GICD_ISACTIVER + w * 4),
                )
            };
            if e | p | a != 0 {
                raw_print(format_args!(
                    "  gicd word {} (INTID {}..): ISENABLER={:#x} ISPENDR={:#x} ISACTIVER={:#x}\n",
                    w, w * 32, e, p, a
                ));
            }
        }
    }
}

/// Give the calling CPU its SGI target bit (once) and remember its affinity.
fn register_current_cpu() -> Option<u8> {
    let percpu = crate::percpu::PercpuBlock::current();
    let existing = percpu.misc_arch_info.gic_target_mask.load(Ordering::Acquire);
    if existing != 0 {
        return Some(existing);
    }
    let bit = NEXT_BIT.fetch_add(1, Ordering::AcqRel);
    if bit >= MAX_CPUS {
        return None;
    }
    ROUTE[bit].store(mpidr_affinity(), Ordering::Release);
    let mask = 1u8 << bit;
    percpu.misc_arch_info.gic_target_mask.store(mask, Ordering::Release);
    Some(mask)
}

/// Called on each secondary CPU (percpu block already installed).
pub(crate) fn init_ap() -> Result<()> {
    if !active() || !redist_init_current() {
        return Err(Error::new(EINVAL));
    }
    unsafe { GicV3CpuIf.init() };
    register_current_cpu().map(|_| ()).ok_or_else(|| Error::new(EINVAL))
}

pub(crate) fn cpu_capacity() -> Option<usize> {
    active().then_some(MAX_CPUS)
}

pub(crate) fn current_cpu_target_mask() -> Option<u8> {
    if !active() {
        return None;
    }
    register_current_cpu()
}

/// Enable a private (SGI/PPI) interrupt in this CPU's redistributor.
pub(crate) fn enable_local_irq(hwirq: u32) -> Result<()> {
    if hwirq >= 32 {
        return Err(Error::new(EINVAL));
    }
    let rd = current_redist().ok_or_else(|| Error::new(EINVAL))?;
    sgi_write(rd, GICR_ISENABLER0, 1 << hwirq);
    Ok(())
}

/// Send SGI `sgi` through ICC_SGI1R_EL1 to the CPUs in `target_mask` (bits as handed out by
/// `register_current_cpu`), or to every other CPU when `None`.
pub(crate) fn send_sgi(sgi: u8, target_mask: Option<u8>) -> Result<()> {
    if sgi >= 16 || !active() {
        return Err(Error::new(EINVAL));
    }
    // ICC_SGI1R_EL1 is a system register: not ordered after earlier Normal-memory stores, so
    // complete all prior accesses (request flag, wake-up queue) before the SGI can be taken.
    unsafe { asm!("dsb ish", options(nostack, preserves_flags)) };
    let sgi1r = |aff: u64, list: u64, rs: u64, irm: u64| -> u64 {
        let (aff1, aff2, aff3) = ((aff >> 8) & 0xff, (aff >> 16) & 0xff, (aff >> 24) & 0xff);
        list | (aff1 << 16) | ((sgi as u64) << 24) | (aff2 << 32) | (irm << 40) | (rs << 44) | (aff3 << 48)
    };
    match target_mask {
        None => unsafe { asm!("msr icc_sgi1r_el1, {}", in(reg) sgi1r(0, 0, 0, 1)) },
        Some(0) => return Err(Error::new(EINVAL)),
        Some(mask) => {
            for bit in 0..MAX_CPUS {
                if mask & (1 << bit) == 0 {
                    continue;
                }
                let aff = ROUTE[bit].load(Ordering::Acquire);
                let aff0 = aff & 0xff;
                // Target list: bit (Aff0 % 16) of the 16-CPU group selected by RS = Aff0 / 16.
                let v = sgi1r(aff, 1 << (aff0 % 16), aff0 / 16, 0);
                unsafe { asm!("msr icc_sgi1r_el1, {}", in(reg) v) };
            }
        }
    }
    unsafe { asm!("isb", options(nostack, preserves_flags)) };
    Ok(())
}

impl InterruptHandler for GicV3 {
    fn irq_handler(&mut self, _irq: u32, _token: &mut CleanLockToken) {}
}

impl InterruptController for GicV3 {
    fn irq_init(
        &mut self,
        fdt_opt: Option<&Fdt>,
        irq_desc: &mut [IrqDesc; 1024],
        ic_idx: usize,
        irq_idx: &mut usize,
    ) -> Result<()> {
        if let Some(fdt) = fdt_opt {
            self.parse(fdt)?;
        }
        // Native GICv3 (device tree): affinity routing, redistributor wake-up.
        // The ACPI path leaves `gicrs` empty and keeps its legacy behaviour.
        let native = !self.gicrs.is_empty();
        if native {
            GICRS.call_once(|| self.gicrs.clone());
            #[cfg(feature = "tick_watch")]
            GICD_PHYS.store(self.gic_dist_if.address - crate::PHYS_OFFSET, Ordering::Relaxed);
            unsafe { self.dist_init() };
            if !self.redist_init_current() {
                error!("gicv3: no redistributor for this CPU (MPIDR {:#x})", mpidr_affinity());
                return Err(Error::new(EINVAL));
            }
        }
        info!("{:X?}", self);

        unsafe {
            self.gic_cpu_if.init();
        }
        if native {
            NATIVE.store(true, Ordering::Release);
            if register_current_cpu().is_none() {
                error!("gicv3: no SGI target slot for the boot CPU");
            }
        }
        let idx = *irq_idx;
        let cnt = if self.gic_dist_if.nirqs > 1024 {
            1024
        } else {
            self.gic_dist_if.nirqs as usize
        };
        let mut i: usize = 0;
        //only support linear irq map now.
        while i < cnt && (idx + i < 1024) {
            irq_desc[idx + i].basic.ic_idx = ic_idx;
            irq_desc[idx + i].basic.ic_irq = i as u32;
            irq_desc[idx + i].basic.used = true;

            i += 1;
        }

        info!("gic irq_range = ({}, {})", idx, idx + cnt);
        self.irq_range = (idx, idx + cnt);
        *irq_idx = idx + cnt;
        Ok(())
    }
    fn irq_ack(&mut self) -> u32 {
        let irq_num = unsafe { self.gic_cpu_if.irq_ack() };
        irq_num
    }
    fn irq_eoi(&mut self, irq_num: u32) {
        unsafe { self.gic_cpu_if.irq_eoi(irq_num) }
    }
    fn irq_enable(&mut self, irq_num: u32) {
        if irq_num < 32 && !self.gicrs.is_empty() {
            // SGI/PPI: banked in this CPU's redistributor SGI frame.
            if let Some(rd) = self.current_redist() {
                self.sgi_write(rd, GICR_ISENABLER0, 1 << irq_num);
            }
            return;
        }
        unsafe { self.gic_dist_if.irq_enable(irq_num) }
    }
    fn irq_disable(&mut self, irq_num: u32) {
        if irq_num < 32 && !self.gicrs.is_empty() {
            if let Some(rd) = self.current_redist() {
                self.sgi_write(rd, GICR_ICENABLER0, 1 << irq_num);
            }
            return;
        }
        unsafe { self.gic_dist_if.irq_disable(irq_num) }
    }
    fn irq_configure(&mut self, irq_data: IrqCell) -> Result<()> {
        let (irq, flags) = match irq_data {
            IrqCell::L3(0, irq, flags) => (irq, flags), // SPI
            _ => return Err(Error::new(EINVAL)),
        };
        let hwirq = irq.checked_add(32).ok_or_else(|| Error::new(EINVAL))?;
        unsafe { self.gic_dist_if.irq_configure(hwirq, flags) }
    }
    fn irq_xlate(&self, irq_data: IrqCell) -> Result<usize> {
        let off = match irq_data {
            IrqCell::L3(0, irq, _flags) => irq as usize + 32, // SPI
            IrqCell::L3(1, irq, _flags) => irq as usize + 16, // PPI
            _ => return Err(Error::new(EINVAL)),
        };
        return Ok(off + self.irq_range.0);
    }
    fn irq_to_virq(&self, hwirq: u32) -> Option<usize> {
        if hwirq >= self.gic_dist_if.nirqs {
            None
        } else {
            Some(self.irq_range.0 + hwirq as usize)
        }
    }
}

#[derive(Debug)]
pub struct GicV3CpuIf;

impl GicV3CpuIf {
    pub unsafe fn init(&mut self) {
        unsafe {
            // Enable system register access
            {
                let value = 1_usize;
                asm!("msr icc_sre_el1, {}", in(reg) value);
                asm!("isb");
            }
            // Set control register
            {
                let value = 0_usize;
                asm!("msr icc_ctlr_el1, {}", in(reg) value);
            }
            // Enable non-secure group 1
            {
                let value = 1_usize;
                asm!("msr icc_igrpen1_el1, {}", in(reg) value);
            }
            // Set CPU0's Interrupt Priority Mask
            {
                let value = 0xFF_usize;
                asm!("msr icc_pmr_el1, {}", in(reg) value);
            }
        }
    }

    unsafe fn irq_ack(&mut self) -> u32 {
        unsafe {
            let mut irq: usize;
            asm!("mrs {}, icc_iar1_el1", out(reg) irq);
            // The handler's loads must not be satisfied before the acknowledge.
            asm!("isb", options(nostack, preserves_flags));
            // INTID is bits 23:0; 1020..1023 are spurious and are filtered by the caller.
            irq &= 0xff_ffff;
            irq as u32
        }
    }

    unsafe fn irq_eoi(&mut self, irq: u32) {
        unsafe {
            asm!("msr icc_eoir1_el1, {}", in(reg) irq as usize);
        }
    }
}
