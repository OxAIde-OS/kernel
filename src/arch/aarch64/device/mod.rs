use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering};

pub mod cpu;
pub mod generic_timer;
pub mod irqchip;
pub mod psci;
pub mod rtc;
pub mod serial;

use crate::dtb::{irqchip::IRQ_CHIP, Fdt};
use fdt::properties::PHandle;
use irqchip::ic_for_chip;

pub static ROOT_IC_IDX: AtomicUsize = AtomicUsize::new(0);
pub static ROOT_IC_IDX_IS_SET: AtomicUsize = AtomicUsize::new(0);

unsafe fn init_root_ic(fdt: &Fdt) {
    unsafe {
        let is_set = ROOT_IC_IDX_IS_SET.load(Ordering::Relaxed);
        if is_set != 0 {
            let ic_idx = ROOT_IC_IDX.load(Ordering::Relaxed);
            info!("Already selected {} as root ic", ic_idx);
            return;
        }

        // The root node's interrupt-parent if it has one; otherwise (ZynqMP,
        // where every device names its own) the controller without a parent.
        let root_irqc_phandle = fdt
            .find_node("/")
            .and_then(|root| root.raw_property("interrupt-parent"))
            .and_then(|prop| prop.as_value::<u32>().ok());
        let ic_idx = match root_irqc_phandle {
            Some(phandle) => IRQ_CHIP.phandle_to_ic_idx(PHandle::new(phandle)),
            None => IRQ_CHIP
                .irq_chip_list
                .chips
                .iter()
                .position(|chip| chip.parents.is_empty()),
        }
        .expect("no root interrupt controller in the devicetree");
        info!("select {} as root ic", ic_idx);
        ROOT_IC_IDX.store(ic_idx, Ordering::Release);
        ROOT_IC_IDX_IS_SET.store(1, Ordering::Release);
    }
}

pub unsafe fn init_devicetree(fdt: &Fdt) {
    unsafe {
        info!("PSCI INIT");
        crate::devices::uart_tegra_tcu::early_puts("D PSCI INIT\r\n");
        psci::init(fdt);
        info!("CPU TOPOLOGY INIT");
        crate::devices::uart_tegra_tcu::early_puts("D CPU TOPOLOGY INIT\r\n");
        cpu::init_topology(fdt);
        info!("IRQCHIP INIT");
        crate::devices::uart_tegra_tcu::early_puts("D IRQCHIP INIT\r\n");
        crate::dtb::irqchip::init(&fdt);
        init_root_ic(&fdt);
        info!("GIT INIT");
        crate::devices::uart_tegra_tcu::early_puts("D GIT INIT\r\n");
        generic_timer::init(fdt);
        info!("SERIAL INIT");
        crate::devices::uart_tegra_tcu::early_puts("D SERIAL INIT\r\n");
        serial::init(fdt);
        info!("RTC INIT");
        crate::devices::uart_tegra_tcu::early_puts("D RTC INIT\r\n");
        rtc::init(fdt);
        crate::devices::uart_tegra_tcu::early_puts("D done\r\n");
    }
}

pub struct ArchPercpuMisc {
    pub gic_target_mask: AtomicU8,
}

impl ArchPercpuMisc {
    pub const fn default() -> Self {
        Self {
            gic_target_mask: AtomicU8::new(0),
        }
    }
}
