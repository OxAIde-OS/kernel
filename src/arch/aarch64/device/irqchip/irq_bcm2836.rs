use super::InterruptController;
use crate::{
    arch::device::{ROOT_IC_IDX, ROOT_IC_IDX_IS_SET},
    dtb::{
        get_mmio_address,
        irqchip::{InterruptHandler, IrqCell, IrqDesc},
        Fdt, FdtNode,
    },
    sync::CleanLockToken,
};
use core::{
    arch::asm,
    ptr::{read_volatile, write_volatile},
    sync::atomic::{AtomicU8, AtomicUsize, Ordering},
};
use syscall::{
    error::{Error, EINVAL},
    Result,
};

const LOCAL_CONTROL: u32 = 0x000;
const LOCAL_PRESCALER: u32 = 0x008;
const LOCAL_GPU_ROUTING: u32 = 0x00C;
const LOCAL_TIMER_INT_CONTROL0: u32 = 0x040;
const LOCAL_MAILBOX_INT_CONTROL0: u32 = 0x050;
const LOCAL_IRQ_PENDING: u32 = 0x060;
/// Mailbox write-set registers: 0x80 + 0x10 * core + 4 * mailbox (write 1 bits to set, raising the mailbox IRQ).
const LOCAL_MAILBOX_SET0: u32 = 0x080;
/// Mailbox read/write-clear registers: 0xC0 + 0x10 * core + 4 * mailbox (write 1 bits to clear).
const LOCAL_MAILBOX_CLR0: u32 = 0x0C0;

const LOCAL_IRQ_CNTPSIRQ: u32 = 0x0;
const LOCAL_IRQ_CNTVIRQ: u32 = 0x3;
/// Pending bits 4..=7 of LOCAL_IRQ_PENDING are mailbox 0..=3 of the reading core.
const LOCAL_IRQ_MAILBOX0: u32 = 0x4;
const LOCAL_IRQ_GPU_FAST: u32 = 0x8;
const LOCAL_IRQ_PMU_FAST: u32 = 0x9;
const LOCAL_IRQ_LAST: u32 = LOCAL_IRQ_PMU_FAST;

#[inline(always)]
fn ffs(num: u32) -> u32 {
    let mut x = num;
    if x == 0 {
        return 0;
    }
    let mut r = 1;
    if (x & 0xffff) == 0 {
        x >>= 16;
        r += 16;
    }
    if (x & 0xff) == 0 {
        x >>= 8;
        r += 8;
    }
    if (x & 0xf) == 0 {
        x >>= 4;
        r += 4;
    }
    if (x & 0x3) == 0 {
        x >>= 2;
        r += 2;
    }
    if (x & 0x1) == 0 {
        r += 1;
    }

    r
}

/// Virtual address of the ARM-local peripheral block; 0 until the controller is initialized.
static LOCAL_BASE: AtomicUsize = AtomicUsize::new(0);
/// Cores (bit n = core n) whose mailbox interrupt is enabled: the targets of "all other CPUs" IPIs.
static IPI_CORES: AtomicU8 = AtomicU8::new(0);

/// Number of IPI kinds carried by mailboxes: mailbox n carries `IpiKind` n (Wakeup, Tlb).
const IPI_MAILBOXES: u32 = 2;

#[inline(always)]
fn current_core() -> u32 {
    let mpidr: usize;
    unsafe { asm!("mrs {}, mpidr_el1", out(reg) mpidr, options(nomem, nostack, preserves_flags)) };
    mpidr as u32 & 0x3
}

#[inline(always)]
unsafe fn local_read(reg: u32) -> u32 {
    unsafe { read_volatile((LOCAL_BASE.load(Ordering::Relaxed) + reg as usize) as *const u32) }
}

#[inline(always)]
unsafe fn local_write(reg: u32, value: u32) {
    unsafe { write_volatile((LOCAL_BASE.load(Ordering::Relaxed) + reg as usize) as *mut u32, value) }
}

pub(crate) fn active() -> bool {
    LOCAL_BASE.load(Ordering::Acquire) != 0
}

/// Bit mask (bit n = core n) identifying the current core, used as the per-CPU IPI target mask.
pub(crate) fn current_core_mask() -> u8 {
    1 << current_core()
}

/// True for the `irq_ack` value of a mailbox IPI interrupt.
pub(crate) fn is_mailbox_irq(raw: u32) -> bool {
    active() && (LOCAL_IRQ_MAILBOX0..LOCAL_IRQ_MAILBOX0 + IPI_MAILBOXES).contains(&raw)
}

pub(crate) fn mailbox_of(raw: u32) -> u32 {
    raw - LOCAL_IRQ_MAILBOX0
}

/// Enable the mailbox IPI interrupts of the current core and add it to the "other CPUs" set.
pub(crate) fn init_current_cpu() {
    let core = current_core();
    unsafe {
        // Drop anything left in this core's IPI mailboxes by firmware, then enable mailbox IRQ 0..IPI_MAILBOXES.
        for mbox in 0..IPI_MAILBOXES {
            local_write(LOCAL_MAILBOX_CLR0 + 0x10 * core + 4 * mbox, u32::MAX);
        }
        local_write(LOCAL_MAILBOX_INT_CONTROL0 + 4 * core, (1 << IPI_MAILBOXES) - 1);
    }
    IPI_CORES.fetch_or(1 << core, Ordering::AcqRel);
}

/// Enable a local (per-core) interrupt source on the current core.
pub(crate) fn enable_local_irq(hwirq: u32) -> Result<()> {
    if !active() || hwirq > LOCAL_IRQ_CNTVIRQ {
        return Err(Error::new(EINVAL));
    }
    let core = current_core();
    unsafe {
        let val = local_read(LOCAL_TIMER_INT_CONTROL0 + 4 * core);
        local_write(LOCAL_TIMER_INT_CONTROL0 + 4 * core, val | (1 << hwirq));
    }
    Ok(())
}

/// Raise IPI `kind` on the cores in `target_mask` (bit n = core n), or on every other enabled core.
pub(crate) fn send_ipi(kind: u8, target_mask: Option<u8>) -> Result<()> {
    if !active() || u32::from(kind) >= IPI_MAILBOXES {
        return Err(Error::new(EINVAL));
    }
    let me = current_core();
    let mask = match target_mask {
        Some(0) => return Err(Error::new(EINVAL)),
        Some(mask) => mask,
        None => IPI_CORES.load(Ordering::Acquire) & !(1 << me),
    };
    unsafe {
        // Order the stores the IPI is meant to publish before the (device) mailbox write.
        asm!("dsb ishst", options(nostack, preserves_flags));
        for core in 0..4u32 {
            if mask & (1 << core) != 0 {
                local_write(LOCAL_MAILBOX_SET0 + 0x10 * core + 4 * u32::from(kind), 1);
            }
        }
        asm!("dsb ish", options(nostack, preserves_flags));
    }
    Ok(())
}

pub struct Bcm2836ArmInterruptController {
    pub address: usize,
    pub irq_range: (usize, usize),
    pub active_cpu: u32,
}

impl Bcm2836ArmInterruptController {
    pub fn new() -> Self {
        Bcm2836ArmInterruptController {
            address: 0,
            irq_range: (0, 0),
            active_cpu: 0,
        }
    }
    pub fn parse(fdt: &Fdt) -> Result<(usize, usize)> {
        if let Some(node) = fdt.all_compatible(&["brcm,bcm2836-l1-intc"]).next() {
            return Bcm2836ArmInterruptController::parse_inner(fdt, &node);
        } else {
            return Err(Error::new(EINVAL));
        }
    }
    fn parse_inner(fdt: &Fdt, node: &FdtNode) -> Result<(usize, usize)> {
        //assert address_cells == 0x1, size_cells == 0x1
        let reg = node
            .reg()
            .unwrap()
            .iter::<usize, usize>()
            .nth(0)
            .unwrap()
            .unwrap();
        let addr = get_mmio_address(fdt, node, &reg).unwrap();

        Ok((addr, reg.len))
    }

    unsafe fn init(&mut self) {
        unsafe {
            debug!("IRQ BCM2836 INIT");
            //init local timer freq
            self.write(LOCAL_CONTROL, 0x0);
            self.write(LOCAL_PRESCALER, 0x8000_0000);

            //routing all irq to core
            self.write(LOCAL_GPU_ROUTING, self.active_cpu);
            debug!("routing all irq to core {}", self.active_cpu);
            debug!("IRQ BCM2836 END");
        }
    }

    unsafe fn read(&self, reg: u32) -> u32 {
        unsafe {
            let val = read_volatile((self.address + reg as usize) as *const u32);
            val
        }
    }

    unsafe fn write(&mut self, reg: u32, value: u32) {
        unsafe {
            write_volatile((self.address + reg as usize) as *mut u32, value);
        }
    }
}

impl InterruptHandler for Bcm2836ArmInterruptController {
    fn irq_handler(&mut self, _irq: u32, _token: &mut CleanLockToken) {}
}

impl InterruptController for Bcm2836ArmInterruptController {
    fn irq_init(
        &mut self,
        fdt_opt: Option<&Fdt>,
        irq_desc: &mut [IrqDesc; 1024],
        ic_idx: usize,
        irq_idx: &mut usize,
    ) -> Result<()> {
        let (base, _size) = match Bcm2836ArmInterruptController::parse(fdt_opt.unwrap()) {
            Ok((a, b)) => (a, b),
            Err(_) => return Err(Error::new(EINVAL)),
        };
        unsafe {
            self.address = base + crate::PHYS_OFFSET;
            LOCAL_BASE.store(self.address, Ordering::Release);
            let cpuid: usize;
            asm!("mrs {}, mpidr_el1", out(reg) cpuid);
            self.active_cpu = cpuid as u32 & 0x3;

            self.init();
            init_current_cpu();
            let idx = *irq_idx;
            let cnt = LOCAL_IRQ_LAST as usize;
            let mut i: usize = 0;
            //only support linear irq map now.
            while i < cnt && (idx + i < 1024) {
                irq_desc[idx + i].basic.ic_idx = ic_idx;
                irq_desc[idx + i].basic.ic_irq = i as u32;
                irq_desc[idx + i].basic.used = true;

                i += 1;
            }

            info!("bcm2836 irq_range = ({}, {})", idx, idx + cnt);
            self.irq_range = (idx, idx + cnt);
            *irq_idx = idx + cnt;
        }

        //raspi 3b+ dts doesn't follow the rule to set root parent interrupt controller
        //so we should set it manually.
        ROOT_IC_IDX.store(ic_idx, Ordering::Relaxed);
        ROOT_IC_IDX_IS_SET.store(1, Ordering::Relaxed);

        Ok(())
    }

    fn irq_ack(&mut self) -> u32 {
        let cpuid: usize;
        unsafe {
            asm!("mrs {}, mpidr_el1", out(reg) cpuid);
        }
        let cpu = cpuid as u32 & 0x3;
        let sources: u32 = unsafe { self.read(LOCAL_IRQ_PENDING + 4 * cpu) };
        let hwirq = ffs(sources).wrapping_sub(1);
        // A mailbox interrupt stays asserted until its bits are cleared: take the IPI out of the mailbox here.
        if (LOCAL_IRQ_MAILBOX0..LOCAL_IRQ_MAILBOX0 + IPI_MAILBOXES).contains(&hwirq) {
            let mbox = hwirq - LOCAL_IRQ_MAILBOX0;
            unsafe {
                let bits = self.read(LOCAL_MAILBOX_CLR0 + 0x10 * cpu + 4 * mbox);
                self.write(LOCAL_MAILBOX_CLR0 + 0x10 * cpu + 4 * mbox, bits);
            }
        }
        hwirq
    }

    fn irq_eoi(&mut self, _irq_num: u32) {}

    fn irq_enable(&mut self, irq_num: u32) {
        debug!("bcm2836 enable {}", irq_num);
        match irq_num {
            // Local timer interrupts 0..=3 (CNTPSIRQ, CNTPNSIRQ, CNTHPIRQ, CNTVIRQ): IRQ enable bit n of
            // the per-core TIMER_INT_CONTROL register. The kernel uses the virtual timer (CNTVIRQ, 3) unless
            // VHE is present, so this must not be limited to the non-secure physical one.
            LOCAL_IRQ_CNTPSIRQ..=LOCAL_IRQ_CNTVIRQ => unsafe {
                let cpuid: usize;
                asm!("mrs {}, mpidr_el1", out(reg) cpuid);
                let cpu = cpuid as u32 & 0x3;
                let mut reg_val = self.read(LOCAL_TIMER_INT_CONTROL0 + 4 * cpu);
                reg_val |= 1 << irq_num;
                self.write(LOCAL_TIMER_INT_CONTROL0 + 4 * cpu, reg_val);
            },
            LOCAL_IRQ_GPU_FAST => {
                //GPU IRQ always enable
            }
            _ => {
                //ignore
            }
        }
    }

    fn irq_disable(&mut self, irq_num: u32) {
        match irq_num {
            LOCAL_IRQ_CNTPSIRQ..=LOCAL_IRQ_CNTVIRQ => unsafe {
                let cpuid: usize;
                asm!("mrs {}, mpidr_el1", out(reg) cpuid);
                let cpu = cpuid as u32 & 0x3;
                let mut reg_val = self.read(LOCAL_TIMER_INT_CONTROL0 + 4 * cpu);
                reg_val &= !(1 << irq_num);
                self.write(LOCAL_TIMER_INT_CONTROL0 + 4 * cpu, reg_val);
            },
            LOCAL_IRQ_GPU_FAST => {
                //GPU IRQ always enable
            }
            _ => {
                //ignore
            }
        }
    }
    fn irq_xlate(&self, irq_data: IrqCell) -> Result<usize> {
        //assert interrupt-cells == 0x2
        match irq_data {
            IrqCell::L2(irq, _) => Ok(irq as usize + self.irq_range.0),
            _ => Err(Error::new(EINVAL)),
        }
    }
    fn irq_to_virq(&self, hwirq: u32) -> Option<usize> {
        if hwirq > LOCAL_IRQ_LAST {
            None
        } else {
            Some(self.irq_range.0 + hwirq as usize)
        }
    }
}
