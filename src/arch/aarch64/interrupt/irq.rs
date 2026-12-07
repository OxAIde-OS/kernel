use crate::{
    arch::{
        device::{generic_timer, irqchip},
        ipi,
    },
    dtb::irqchip::IRQ_CHIP,
    sync::CleanLockToken,
};

// use crate::percpu::PercpuBlock;

unsafe fn dispatch() {
    let (raw_iar, hwirq, virq) = irqchip::acknowledge_root();
    crate::percpu::PercpuBlock::current().set_crumb(7, hwirq);
    if ipi::handle(hwirq, raw_iar) {
        return;
    }

    let mut token = unsafe { CleanLockToken::new() };
    #[cfg(feature = "irq_trace")]
    if hwirq >= 32 && hwirq < 1020 {
        crate::irq_trace::record(1, hwirq as u32);
    }
    if generic_timer::handle(hwirq, raw_iar, &mut token) {
        return;
    }

    if let Some(virq) = virq
        && virq < 1024
    {
        unsafe { IRQ_CHIP.trigger_virq(virq as u32, &mut token) };
    } else if hwirq < 1020 {
        println!("unexpected irq num {}", hwirq);
        irqchip::end_root(raw_iar);
    }
    // IDs 1020..1023 are the GIC's spurious values (e.g. a level interrupt
    // masked by `trigger_virq` after it was signalled): nothing was
    // acknowledged, so there is nothing to end and nothing to report.
}

exception_stack!(irq_at_el0, |_stack| {
    unsafe { dispatch() };
    // feature preempt_wake: a device IRQ that woke a context on this CPU lets it run now, not at the next tick.
    #[cfg(any(feature = "preempt_wake", feature = "preempt_wake_irq"))]
    {
        let mut token = unsafe { CleanLockToken::new() };
        crate::context::switch::preempt_if_woken(&mut token);
    }
});

exception_stack!(irq_at_el1, |_stack| { unsafe { dispatch() } });

/*
pub unsafe fn irq_handler_gentimer(irq: u32) {
    GENTIMER.clear_irq();
    {
        *time::OFFSET.lock() += GENTIMER.clk_freq as u128;
    }

    timeout::trigger();

    context::switch::tick();

    trigger(irq);
    GENTIMER.reload_count();
}
*/
