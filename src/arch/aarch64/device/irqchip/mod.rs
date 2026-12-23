use crate::dtb::{
    irqchip::{InterruptController, IRQ_CHIP},
    Fdt, FdtNode,
};
use alloc::boxed::Box;
use fdt::properties::PHandle;

pub(crate) mod gic;
pub(crate) mod gicv3;
mod irq_bcm2835;
mod irq_bcm2836;
mod null;

pub(crate) fn new_irqchip(ic_str: &str) -> Option<Box<dyn InterruptController>> {
    if ic_str.contains("arm,gic-v3") {
        Some(Box::new(gicv3::GicV3::new()))
    } else if ic_str.contains("arm,cortex-a15-gic") || ic_str.contains("arm,gic-400") {
        Some(Box::new(gic::GenericInterruptController::new()))
    } else if ic_str.contains("brcm,bcm2836-l1-intc") {
        Some(Box::new(irq_bcm2836::Bcm2836ArmInterruptController::new()))
    } else if ic_str.contains("brcm,bcm2836-armctrl-ic") {
        Some(Box::new(irq_bcm2835::Bcm2835ArmInterruptController::new()))
    } else {
        warn!("no driver for interrupt controller {:?}", ic_str);
        //TODO: return None and handle it properly
        Some(Box::new(null::Null))
    }
}

pub(crate) fn ic_for_chip(fdt: &Fdt, node: &FdtNode) -> Option<usize> {
    if let Some(_) = node.raw_property("interrupts-extended") {
        error!("multi-parented device not supported");
        None
    } else if let Some((irqc_phandle, _)) = crate::dtb::interrupt_parent_info(node) {
        // Resolved per the DT spec (own interrupt-parent, else inherited
        // from an ancestor); the root node need not have one (ZynqMP).
        let _ = fdt;
        unsafe { IRQ_CHIP.phandle_to_ic_idx(irqc_phandle) }
    } else {
        error!("no irq parent found");
        None
    }
}

/// Hardware interrupt numbers reported for BCM2836 mailbox IPIs: `IPI_HWIRQ_BASE + IpiKind`. They are kept
/// apart from the local timer numbers (0..=3), which the GIC-style IPI numbering (SGI 0, 1) would collide with.
pub(crate) const IPI_HWIRQ_BASE: u32 = 0x100;

pub(crate) fn init_ap() -> syscall::Result<()> {
    if irq_bcm2836::active() {
        irq_bcm2836::init_current_cpu();
        let mask = irq_bcm2836::current_core_mask();
        crate::percpu::PercpuBlock::current()
            .misc_arch_info
            .gic_target_mask
            .store(mask, core::sync::atomic::Ordering::Release);
        return Ok(());
    }
    // Secondary CPU activation currently supports the memory-mapped GICv2
    // interface. GICv3 remains on the safe single-CPU fallback path.
    if gicv3::active() {
        gicv3::init_ap()
    } else if gic::active() {
        gic::init_current_cpu()?;
        gic::current_cpu_target_mask()
            .map(|_| ())
            .ok_or_else(|| syscall::Error::new(syscall::error::EINVAL))
    } else {
        Err(syscall::Error::new(syscall::error::ENODEV))
    }
}

pub(crate) fn cpu_capacity() -> Option<usize> {
    // The BCM2836 ARM-local block has per-core mailboxes for four cores.
    if irq_bcm2836::active() {
        return Some(4);
    }
    if gicv3::active() {
        return gicv3::cpu_capacity();
    }
    gic::cpu_capacity()
}

pub(crate) fn current_cpu_target_mask() -> Option<u8> {
    if irq_bcm2836::active() {
        let me = crate::percpu::PercpuBlock::current();
        // The BSP records its mask lazily: the controller was initialized on this core.
        let mask = irq_bcm2836::current_core_mask();
        me.misc_arch_info
            .gic_target_mask
            .store(mask, core::sync::atomic::Ordering::Release);
        return Some(mask);
    }
    if gicv3::active() {
        return gicv3::current_cpu_target_mask();
    }
    gic::active().then(gic::current_cpu_target_mask).flatten()
}

pub(crate) fn enable_local_irq(hwirq: u32) -> syscall::Result<()> {
    if irq_bcm2836::active() {
        irq_bcm2836::enable_local_irq(hwirq)
    } else if gicv3::active() {
        gicv3::enable_local_irq(hwirq)
    } else if gic::active() {
        gic::enable_local_irq(hwirq)
    } else {
        Err(syscall::Error::new(syscall::error::ENODEV))
    }
}

pub(crate) fn acknowledge_root() -> (u32, u32, Option<usize>) {
    if let Some(raw) = gic::acknowledge_local() {
        let hwirq = raw & 0x3ff;
        return (raw, hwirq, gic::virq_for(raw));
    }

    unsafe {
        let ic = &mut IRQ_CHIP.irq_chip_list.chips
            [super::ROOT_IC_IDX.load(core::sync::atomic::Ordering::Acquire)]
        .ic;
        let raw = ic.irq_ack();
        if irq_bcm2836::is_mailbox_irq(raw) {
            return (raw, IPI_HWIRQ_BASE + irq_bcm2836::mailbox_of(raw), None);
        }
        (raw, raw, ic.irq_to_virq(raw))
    }
}

pub(crate) fn end_root(raw_iar: u32) {
    if gic::end_local(raw_iar) {
        return;
    }
    unsafe {
        IRQ_CHIP.irq_chip_list.chips
            [super::ROOT_IC_IDX.load(core::sync::atomic::Ordering::Acquire)]
        .ic
        .irq_eoi(raw_iar);
    }
}

pub(crate) fn send_sgi(sgi: u8, target_mask: Option<u8>) -> syscall::Result<()> {
    if irq_bcm2836::active() {
        return irq_bcm2836::send_ipi(sgi, target_mask);
    }
    if gicv3::active() {
        return gicv3::send_sgi(sgi, target_mask);
    }
    gic::send_sgi(sgi, target_mask)
}

/// True when IPIs are BCM2836 mailbox interrupts rather than GIC SGIs.
pub(crate) fn mailbox_ipis() -> bool {
    irq_bcm2836::active()
}
