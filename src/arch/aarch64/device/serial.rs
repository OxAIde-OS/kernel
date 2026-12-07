use alloc::boxed::Box;

pub use crate::dtb::serial::COM1;
use crate::{
    arch::device::irqchip::ic_for_chip,
    dtb::{
        diag_uart_node, get_interrupt,
        irqchip::{register_irq, InterruptHandler, IRQ_CHIP},
        Fdt,
    },
    scheme::irq::irq_trigger,
    sync::CleanLockToken,
};

/// Register block of the PL011 to poll (0 = none).
static POLL_BASE: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// Called from the BSP timer tick: drain the UART RX FIFO if there is no RX interrupt.
/// Lock-free, so a CPU printing to the console cannot make the poll skip a tick.
pub fn poll_rx(token: &mut CleanLockToken) {
    let base = POLL_BASE.load(core::sync::atomic::Ordering::Relaxed);
    if base != 0 {
        unsafe { crate::devices::uart_pl011::SerialPort::poll_raw(base, token) };
    }
}

pub struct Com1Irq {}

impl InterruptHandler for Com1Irq {
    fn irq_handler(&mut self, irq: u32, token: &mut CleanLockToken) {
        COM1.lock().receive(token);
        unsafe {
            // FIXME add_irq accepts a u8 as irq number
            // PercpuBlock::current().stats.add_irq(irq);
            irq_trigger(irq.try_into().unwrap(), token);
            IRQ_CHIP.irq_eoi(irq);
        }
    }
}

pub unsafe fn init(fdt: &Fdt<'_>) {
    unsafe {
        let Some(node) = diag_uart_node(fdt) else {
            error!("diagnostic serial port not found in devicetree");
            return;
        };
        let Some(irq) = get_interrupt(&node, 0) else {
            error!("diagnostic serial port interrupt not found: polling RX from the timer tick");
            if let crate::devices::serial::SerialKind::Pl011(p) = &*COM1.lock() {
                POLL_BASE.store(p.base_address(), core::sync::atomic::Ordering::Relaxed);
            }
            return;
        };
        let Some(ic_idx) = ic_for_chip(&fdt, &node) else {
            error!("serial port irq parent not found");
            return;
        };

        if let Err(err) = IRQ_CHIP.irq_chip_list.chips[ic_idx].ic.irq_configure(irq) {
            error!("serial port interrupt configuration failed: {:?}", err);
            return;
        }

        let Ok(virq) = IRQ_CHIP.irq_chip_list.chips[ic_idx].ic.irq_xlate(irq) else {
            error!("serial port interrupt translation failed");
            return;
        };
        if COM1.lock().init_full().is_err() {
            error!("failed to initialize diagnostic serial port");
            return;
        }

        info!("serial_port virq = {}", virq);
        register_irq(virq as u32, Box::new(Com1Irq {}));
        COM1.lock().enable_irq();
        IRQ_CHIP.irq_enable(virq as u32);
    }
}

pub unsafe fn init_acpi(irq: u32) {
    unsafe {
        //TODO: what should chip index be?
        let virq = IRQ_CHIP.irq_chip_list.chips[0].ic.irq_to_virq(irq).unwrap();
        info!("serial_port virq = {}", virq);
        register_irq(virq as u32, Box::new(Com1Irq {}));
        COM1.lock().enable_irq();
        IRQ_CHIP.irq_enable(virq as u32);
    }
}

/// Lock-free console output for stall diagnostics: writes straight to the polled PL011 (no locks, so it works when
/// another CPU holds the log or console lock). Output may interleave with other CPUs' text.
pub fn raw_print(args: core::fmt::Arguments<'_>) {
    use core::fmt::Write;
    struct Raw(usize);
    impl Write for Raw {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            for b in s.bytes() {
                if b == b'\n' {
                    unsafe { Self::put(self.0, b'\r') };
                }
                unsafe { Self::put(self.0, b) };
            }
            Ok(())
        }
    }
    impl Raw {
        unsafe fn put(base: usize, b: u8) {
            let mut spins = 0u32;
            while unsafe { core::ptr::read_volatile((base + 0x18) as *const u32) } & (1 << 5) != 0 {
                spins += 1;
                if spins > 1_000_000 {
                    return;
                }
            }
            unsafe { core::ptr::write_volatile(base as *mut u32, b as u32) };
        }
    }
    let base = POLL_BASE.load(core::sync::atomic::Ordering::Relaxed);
    if base != 0 {
        let _ = Raw(base).write_fmt(args);
    }
}

/// Lock-free dump of a fatal exception: CPU, ELR/ESR/FAR/SPSR/SP_EL0 and the kernel frame-pointer chain. The locked
/// println! path can deadlock when the fault happens while the log lock is held (the CPU then spins silently).
pub fn raw_fault_dump(what: &str, stack: &crate::arch::aarch64::interrupt::InterruptStack) {
    use core::sync::atomic::{AtomicBool, Ordering};
    static IN_DUMP: AtomicBool = AtomicBool::new(false);
    let far: usize;
    unsafe { core::arch::asm!("mrs {}, far_el1", out(reg) far) };
    let (elr, esr, spsr, sp0) = (
        stack.iret.elr_el1,
        stack.iret.esr_el1,
        stack.iret.spsr_el1,
        stack.iret.sp_el0,
    );
    let (x29, x30) = (stack.preserved.x29, stack.preserved.x30);
    raw_print(format_args!(
        "\nFATAL EXC [{}] cpu {} ELR={:#x} ESR={:#x} FAR={:#x} SPSR={:#x} SP_EL0={:#x} LR={:#x} FP={:#x}\n",
        what,
        crate::cpu_id(),
        elr,
        esr,
        far,
        spsr,
        sp0,
        x30,
        x29
    ));
    if IN_DUMP.swap(true, Ordering::AcqRel) {
        return;
    }
    // Walk the frame-pointer chain while it stays in the kernel half and 16-byte aligned.
    let mut fp = x29;
    for i in 0..16 {
        if fp < 0xffff_0000_0000_0000 || fp & 0xf != 0 {
            break;
        }
        let (next, ret) = unsafe { (*(fp as *const usize), *((fp + 8) as *const usize)) };
        raw_print(format_args!("  #{} ret={:#x}\n", i, ret));
        if next <= fp {
            break;
        }
        fp = next;
    }
    IN_DUMP.store(false, Ordering::Release);
}
