use spin::Once;

use super::{cpu::registers::control_regs, ic_for_chip, irqchip};
use crate::{
    context::{self, timeout},
    dtb::{get_interrupt, irqchip::IRQ_CHIP, Fdt},
    scheme::irq::irq_trigger,
    sync::CleanLockToken,
    time,
};
use syscall::{Error, Result, EINVAL, ENODEV};

/// Counter ticks per scheduler tick. The scheduler's accounting assumes
/// `NANOS_PER_TICK` (2.25 ms, the x86 rate); aarch64 used 100 Hz, so a time
/// slice (TICK_INTERVAL ticks) was 30 ms instead of 6.75 ms and a context
/// woken on a busy CPU could wait that long.
fn tick_reload(clk_freq: u32) -> u32 {
    (u64::from(clk_freq) * crate::context::switch::NANOS_PER_TICK as u64 / 1_000_000_000) as u32
}

bitflags! {
    struct TimerCtrlFlags: u32 {
        const ENABLE = 1 << 0;
        const IMASK = 1 << 1;
        const ISTATUS = 1 << 2;
    }
}

#[derive(Clone, Copy)]
struct TimerConfig {
    use_virtual: bool,
    clk_freq: u32,
    reload_count: u32,
    hwirq: u32,
    virq: u32,
}

static TIMER: Once<TimerConfig> = Once::new();

pub(crate) fn ready() -> bool {
    TIMER.get().is_some()
}

pub unsafe fn init(fdt: &Fdt<'_>) {
    let use_virtual = unsafe { !control_regs::vhe_present() };
    debug!("generic_timer use_virtual_timer = {:?}", use_virtual);

    let clk_freq = unsafe { control_regs::cntfrq_el0() };
    if clk_freq == 0 {
        error!("architected timer reports zero frequency");
        return;
    }

    let Some(node) = fdt
        .all_compatible(&["arm,armv8-timer", "arm,armv7-timer"])
        .next()
    else {
        error!("architected timer not found in devicetree");
        return;
    };
    let irq_index = if use_virtual { 2 } else { 1 };
    let Some(irq) = get_interrupt(&node, irq_index) else {
        error!("architected timer is missing interrupt index {}", irq_index);
        return;
    };
    debug!("architected timer irq = {:?}", irq);

    let Some(ic_idx) = ic_for_chip(fdt, &node) else {
        error!("failed to find interrupt parent for architected timer");
        return;
    };
    let Ok(virq) = (unsafe { IRQ_CHIP.irq_chip_list.chips[ic_idx].ic.irq_xlate(irq) }) else {
        error!("failed to translate architected timer interrupt");
        return;
    };
    let Some(desc) = (unsafe { IRQ_CHIP.irq_desc.get(virq) }) else {
        error!(
            "architected timer virq {} is outside the descriptor table",
            virq
        );
        return;
    };

    let config = TimerConfig {
        use_virtual,
        clk_freq,
        reload_count: tick_reload(clk_freq),
        hwirq: desc.basic.ic_irq,
        virq: virq as u32,
    };
    if config.reload_count == 0 {
        error!("architected timer frequency is too low");
        return;
    }

    info!(
        "architected timer virq = {} ({})",
        virq,
        if use_virtual {
            "virtual"
        } else {
            "non-secure physical"
        }
    );
    let config = TIMER.call_once(|| config);
    program_current(config);
    unsafe { IRQ_CHIP.irq_enable(config.virq) };
}

pub unsafe fn init_acpi(non_secure_physical_gsiv: u32, virtual_gsiv: u32) {
    let use_virtual = unsafe { !control_regs::vhe_present() };
    let clk_freq = unsafe { control_regs::cntfrq_el0() };
    if clk_freq == 0 {
        error!("architected timer reports zero frequency");
        return;
    }
    let hwirq = if use_virtual {
        virtual_gsiv
    } else {
        non_secure_physical_gsiv
    };
    let reload_count = tick_reload(clk_freq);
    if reload_count == 0 {
        error!("architected timer frequency is too low");
        return;
    }
    let config = TIMER.call_once(|| TimerConfig {
        use_virtual,
        clk_freq,
        reload_count,
        hwirq,
        virq: hwirq,
    });
    info!(
        "architected timer virq = {} ({})",
        config.virq,
        if config.use_virtual {
            "virtual"
        } else {
            "non-secure physical"
        }
    );
    program_current(config);
    unsafe { IRQ_CHIP.irq_enable(config.virq) };
}

pub(crate) fn init_ap() -> Result<()> {
    let config = TIMER.get().ok_or_else(|| Error::new(ENODEV))?;
    if unsafe { control_regs::cntfrq_el0() } != config.clk_freq {
        return Err(Error::new(EINVAL));
    }
    program_current(config);
    irqchip::enable_local_irq(config.hwirq)
}

/// Consume one local timer interrupt while an AP is still booting.
///
/// This deliberately avoids the scheduler-facing timer handler: the AP does
/// not have a current context until after the boot handshake completes.
pub(crate) fn complete_ap_self_test(hwirq: u32, raw_iar: u32) -> bool {
    let Some(config) = TIMER.get().filter(|config| config.hwirq == hwirq) else {
        return false;
    };
    if !read_ctrl(config).contains(TimerCtrlFlags::ISTATUS) {
        return false;
    }

    let mut ctrl = read_ctrl(config);
    ctrl.insert(TimerCtrlFlags::IMASK);
    write_ctrl(config, ctrl);
    irqchip::end_root(raw_iar);
    program_current(config);
    true
}

fn read_ctrl(config: &TimerConfig) -> TimerCtrlFlags {
    TimerCtrlFlags::from_bits_truncate(if config.use_virtual {
        unsafe { control_regs::vtmr_ctrl() }
    } else {
        unsafe { control_regs::ptmr_ctrl() }
    })
}

fn write_ctrl(config: &TimerConfig, ctrl: TimerCtrlFlags) {
    if config.use_virtual {
        unsafe { control_regs::vtmr_ctrl_write(ctrl.bits()) };
    } else {
        unsafe { control_regs::ptmr_ctrl_write(ctrl.bits()) };
    }
}

fn program_current(config: &TimerConfig) {
    if config.use_virtual {
        unsafe { control_regs::vtmr_tval_write(config.reload_count) };
    } else {
        unsafe { control_regs::ptmr_tval_write(config.reload_count) };
    }
    let mut ctrl = read_ctrl(config);
    ctrl.insert(TimerCtrlFlags::ENABLE);
    ctrl.remove(TimerCtrlFlags::IMASK);
    write_ctrl(config, ctrl);
}

pub(crate) fn handle(hwirq: u32, raw_iar: u32, token: &mut CleanLockToken) -> bool {
    let Some(config) = TIMER.get().filter(|config| config.hwirq == hwirq) else {
        return false;
    };

    let mut ctrl = read_ctrl(config);
    if ctrl.contains(TimerCtrlFlags::ISTATUS) {
        ctrl.insert(TimerCtrlFlags::IMASK);
        write_ctrl(config, ctrl);
    }

    let cpu_id = crate::cpu_id();
    #[cfg(feature = "hang_diag")]
    heartbeat(cpu_id);
    #[cfg(all(feature = "tick_watch", not(feature = "hang_diag")))]
    tick_watch(cpu_id);

    if cpu_id == crate::cpu_set::LogicalCpuId::BSP {
        *time::OFFSET.write(token.token()) += config.clk_freq as u128;
    }

    // The GIC CPU interface is local to the CPU which acknowledged this
    // interrupt. Complete it and re-arm the local timer before tick() can
    // switch to a context which may subsequently resume on another CPU.
    irqchip::end_root(raw_iar);
    program_current(config);
    #[cfg(feature = "hang_diag")]
    {
        let me = crate::percpu::PercpuBlock::current();
        me.timer_dl.store(
            unsafe { control_regs::cntvct_el0() } + u64::from(config.reload_count),
            core::sync::atomic::Ordering::Relaxed,
        );
        let g = irqchip::gic::dump_current_cpu();
        me.gic_snap.store(
            (u64::from(g[1]) << 32) | u64::from(g[2]),
            core::sync::atomic::Ordering::Relaxed,
        );
    }

    if cpu_id == crate::cpu_set::LogicalCpuId::BSP {
        timeout::trigger(token);
        super::serial::poll_rx(token);

        if let Ok(irq) = u8::try_from(config.virq) {
            irq_trigger(irq, token);
        }
    }
    context::switch::tick(token);
    true
}

/// Light-weight stall detector (feature `tick_watch`, for when hang_diag changes the timing too
/// much): each tick stamps this CPU; if another CPU has not ticked for 3 s, print the tick ages,
/// the TLB-shootdown flags and the GICv3 pending/active state once, lock-free.
#[cfg(all(feature = "tick_watch", not(feature = "hang_diag")))]
fn tick_watch(cpu_id: crate::cpu_set::LogicalCpuId) {
    use core::sync::atomic::{AtomicBool, Ordering};
    static REPORTED: AtomicBool = AtomicBool::new(false);
    let now = unsafe { control_regs::cntvct_el0() };
    let freq = u64::from(unsafe { control_regs::cntfrq_el0() }).max(1);
    crate::percpu::PercpuBlock::current().last_tick.store(now, Ordering::Relaxed);
    if REPORTED.load(Ordering::Relaxed) {
        return;
    }
    let mut stale = false;
    for blk in crate::percpu::all_percpu_blocks() {
        let t = blk.last_tick.load(Ordering::Relaxed);
        if blk.cpu_id != cpu_id && t != 0 && now.saturating_sub(t) > freq * 3 {
            stale = true;
        }
    }
    if stale && !REPORTED.swap(true, Ordering::AcqRel) {
        super::serial::raw_print(format_args!("\nTICK-WATCH: cpu {} sees a CPU without ticks for 3 s\n", cpu_id));
        for blk in crate::percpu::all_percpu_blocks() {
            let t = blk.last_tick.load(Ordering::Relaxed);
            super::serial::raw_print(format_args!(
                "  cpu {}: last tick {} ms ago, wants_shootdown={}\n",
                blk.cpu_id,
                now.saturating_sub(t) * 1000 / freq,
                blk.wants_tlb_shootdown.load(Ordering::Relaxed)
            ));
        }
        super::irqchip::gicv3::dump_state_raw();
    }
}

#[cfg(feature = "hang_diag")]
/// Diagnostic (old-tracker#18): every tick stamps this CPU; if another CPU has not ticked for 3 s, print every CPU's
/// breadcrumb and tick age through the lock-free UART path (once). A CPU spinning with IRQs masked shows up here.
fn heartbeat(cpu_id: crate::cpu_set::LogicalCpuId) {
    use core::sync::atomic::{AtomicBool, Ordering};
    static REPORTED: AtomicBool = AtomicBool::new(false);
    let now = unsafe { control_regs::cntvct_el0() };
    let freq = u64::from(unsafe { control_regs::cntfrq_el0() }).max(1);
    let me = crate::percpu::PercpuBlock::current();
    me.last_tick.store(now, Ordering::Relaxed);
    // Lost-wake detector: wake-ups queued to this CPU but not drained for 3 s while it keeps ticking.
    {
        let q = me.diag_wake[0].load(Ordering::Relaxed) + me.diag_wake[2].load(Ordering::Relaxed);
        let d = me.diag_wake[1].load(Ordering::Relaxed);
        if q > d {
            let since = me.diag_wake[4].load(Ordering::Relaxed);
            if since == 0 {
                me.diag_wake[4].store(now, Ordering::Relaxed);
            } else if now.saturating_sub(since) > freq * 3
                && me.diag_wake[5].swap(1, Ordering::Relaxed) == 0
            {
                super::serial::raw_print(format_args!(
                    "\nWAKE PENDING: cpu {} has queued={} requeued={} drained={} prev-skipped={} (pending {} for >3 s)\n",
                    cpu_id,
                    me.diag_wake[0].load(Ordering::Relaxed),
                    me.diag_wake[2].load(Ordering::Relaxed),
                    me.diag_wake[1].load(Ordering::Relaxed),
                    me.diag_wake[3].load(Ordering::Relaxed),
                    q - d
                ));
            }
        } else {
            me.diag_wake[4].store(0, Ordering::Relaxed);
        }
    }
    if REPORTED.load(Ordering::Relaxed) {
        return;
    }
    let mut stale = false;
    for blk in crate::percpu::all_percpu_blocks() {
        let t = blk.last_tick.load(Ordering::Relaxed);
        if blk.cpu_id != cpu_id && t != 0 && now.saturating_sub(t) > freq * 3 {
            stale = true;
        }
    }
    if stale && !REPORTED.swap(true, Ordering::AcqRel) {
        super::serial::raw_print(format_args!("\nHEARTBEAT: cpu {} sees a CPU without ticks for 3 s\n", cpu_id));
        for blk in crate::percpu::all_percpu_blocks() {
            let c = blk.crumb.load(Ordering::Relaxed);
            let t = blk.last_tick.load(Ordering::Relaxed);
            super::serial::raw_print(format_args!(
                "  cpu {}: last tick {} ms ago, crumb code {} arg {:#x}, wants_shootdown={}\n",
                blk.cpu_id,
                now.saturating_sub(t) * 1000 / freq,
                c >> 32,
                c & 0xffff_ffff,
                blk.wants_tlb_shootdown.load(Ordering::Relaxed)
            ));
            super::serial::raw_print(format_args!(
                "     wakes: queued={} drained={} requeued={} prev-skipped={}\n",
                blk.diag_wake[0].load(Ordering::Relaxed),
                blk.diag_wake[1].load(Ordering::Relaxed),
                blk.diag_wake[2].load(Ordering::Relaxed),
                blk.diag_wake[3].load(Ordering::Relaxed)
            ));
            let dl = blk.timer_dl.load(Ordering::Relaxed);
            let gs = blk.gic_snap.load(Ordering::Relaxed);
            super::serial::raw_print(format_args!(
                "     at its last tick: timer deadline {} ms {} now, ISPENDR0={:#x} ISACTIVER0={:#x}\n",
                if dl > now { (dl - now) * 1000 / freq } else { (now - dl) * 1000 / freq },
                if dl > now { "after" } else { "before" },
                gs >> 32,
                gs & 0xffff_ffff
            ));
        }
        let g = irqchip::gic::dump_current_cpu();
        let ctl = unsafe { control_regs::vtmr_ctrl() };
        super::serial::raw_print(format_args!(
            "  cpu {} now (GIC banked): ISENABLER0={:#x} ISPENDR0={:#x} ISACTIVER0={:#x} SPENDSGIR0={:#x} RPR={:#x} HPPIR={:#x} PMR={:#x} GICC_CTLR={:#x} SPI ISPENDR1={:#x} ISACTIVER1={:#x} CNTV_CTL={:#x}\n",
            cpu_id, g[0], g[1], g[2], g[3], g[4], g[5], g[6], g[7], g[8], g[9], ctl
        ));
    }
}
