use alloc::vec::Vec;
use core::arch::asm;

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

    /// Virtual address of the redistributor RD frame whose affinity matches the calling CPU.
    fn current_redist(&self) -> Option<usize> {
        let want = mpidr_affinity();
        for &(phys, len) in &self.gicrs {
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

    fn sgi_write(&self, rd: usize, reg: usize, val: u32) {
        unsafe { wr32(rd + GICR_SGI_FRAME + reg, val) }
    }

    /// Wake this CPU's redistributor and put its SGIs/PPIs in a known state
    /// (group 1, priority 0xa0, all disabled and not pending/active).
    fn redist_init_current(&self) -> bool {
        let Some(rd) = self.current_redist() else {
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
        self.sgi_write(rd, GICR_ICENABLER0, 0xffff_ffff);
        self.sgi_write(rd, GICR_ICPENDR0, 0xffff_ffff);
        self.sgi_write(rd, GICR_ICACTIVER0, 0xffff_ffff);
        self.sgi_write(rd, GICR_IGROUPR0, 0xffff_ffff);
        for irq in (0..32).step_by(4) {
            self.sgi_write(rd, GICR_IPRIORITYR0 + irq, 0xa0a0_a0a0);
        }
        info!("gicv3: redistributor at {:#x} awake (affinity {:#x})", rd, mpidr_affinity());
        true
    }
}

// TODO(SMP): secondary CPUs need redist_init_current() + GicV3CpuIf::init() in init_ap(),
// and IPIs need SGIs through ICC_SGI1R_EL1 (send_sgi). GICv3 stays single-CPU for now.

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
            irq &= 0x1ff;
            if irq == 1023 {
                panic!("irq_ack: got ID 1023!!!");
            }
            irq as u32
        }
    }

    unsafe fn irq_eoi(&mut self, irq: u32) {
        unsafe {
            asm!("msr icc_eoir1_el1, {}", in(reg) irq as usize);
        }
    }
}
