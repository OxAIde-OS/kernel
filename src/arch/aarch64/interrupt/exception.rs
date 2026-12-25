use ::syscall::Exception;
use rmm::VirtualAddress;

use crate::{
    context::signal::{excp_handler, raise_fault_signal},
    memory::{ArchIntCtx, GenericPfFlags},
    sync::CleanLockToken,
    syscall,
};

use super::InterruptStack;

exception_stack!(synchronous_exception_at_el1_with_sp0, |stack| {
    crate::arch::device::serial::raw_fault_dump("sync el1 sp0", stack);
    println!("Synchronous exception at EL1 with SP0");
    stack.trace();
    loop {}
});

fn exception_code(esr: usize) -> u8 {
    ((esr >> 26) & 0x3f) as u8
}
fn iss(esr: usize) -> u32 {
    (esr & 0x01ff_ffff) as u32
}

// Linux/Redox signal numbers.
const SIGILL: usize = 4;
const SIGTRAP: usize = 5;
const SIGBUS: usize = 7;
const SIGFPE: usize = 8;
const SIGSEGV: usize = 11;

/// Map an EL0 synchronous exception (ESR_EL1 EC and the abort FSC) to the POSIX signal x86_64
/// raises for the equivalent fault.
fn fault_signal(esr: usize) -> usize {
    let fsc = esr & 0x3f;
    match exception_code(esr) {
        // Instruction / data abort from a lower EL: alignment and external aborts are bus
        // errors, translation / access flag / permission faults are segmentation faults.
        0b100000 | 0b100100 => match fsc {
            0b100001 | 0b010000..=0b010111 => SIGBUS,
            _ => SIGSEGV,
        },
        // PC / SP alignment faults.
        0b100010 | 0b100110 => SIGBUS,
        // BRK, breakpoint, software step, watchpoint.
        0b111100 | 0b110000 | 0b110010 | 0b110100 => SIGTRAP,
        // Floating-point exception.
        0b101100 => SIGFPE,
        // Unknown / undefined instruction, trapped SIMD/SVE/system instructions, illegal state.
        _ => SIGILL,
    }
}

unsafe fn far_el1() -> usize {
    unsafe {
        let ret: usize;
        core::arch::asm!("mrs {}, far_el1", out(reg) ret);
        ret
    }
}

unsafe fn instr_data_abort_inner(
    stack: &mut InterruptStack,
    from_user: bool,
    instr_not_data: bool,
    _from: &str,
) -> bool {
    unsafe {
        let iss = iss(stack.iret.esr_el1);
        let fsc = iss & 0x3F;
        //dbg!(fsc);

        let was_translation_fault = fsc >= 0b000100 && fsc <= 0b000111;
        //let was_permission_fault = fsc >= 0b001101 && fsc <= 0b001111;
        let write_not_read_if_data = iss & (1 << 6) != 0;

        let mut flags = GenericPfFlags::empty();
        flags.set(GenericPfFlags::PRESENT, !was_translation_fault);

        // TODO: RMW instructions may "involve" writing to (possibly invalid) memory, but AArch64
        // doesn't appear to require that flag to be set if the read alone would trigger a fault.
        flags.set(
            GenericPfFlags::INVOLVED_WRITE,
            write_not_read_if_data && !instr_not_data,
        );
        flags.set(GenericPfFlags::INSTR_NOT_DATA, instr_not_data);
        flags.set(GenericPfFlags::USER_NOT_SUPERVISOR, from_user);

        let faulting_addr = VirtualAddress::new(far_el1());
        //dbg!(faulting_addr, flags, from);

        crate::memory::page_fault_handler(stack, flags, faulting_addr).is_ok()
    }
}

unsafe fn cntfrq_el0() -> usize {
    unsafe {
        let ret: usize;
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) ret);
        ret
    }
}

unsafe fn cntpct_el0() -> usize {
    unsafe {
        let ret: usize;
        core::arch::asm!("mrs {}, cntpct_el0", out(reg) ret);
        ret
    }
}

unsafe fn cntvct_el0() -> usize {
    unsafe {
        let ret: usize;
        core::arch::asm!("mrs {}, cntvct_el0", out(reg) ret);
        ret
    }
}

unsafe fn instr_trapped_msr_mrs_inner(
    stack: &mut InterruptStack,
    _from_user: bool,
    _instr_not_data: bool,
    _from: &str,
) -> bool {
    unsafe {
        let iss = iss(stack.iret.esr_el1);
        // let res0 = (iss & 0x1C0_0000) >> 22;
        let op0 = (iss & 0x030_0000) >> 20;
        let op2 = (iss & 0x00e_0000) >> 17;
        let op1 = (iss & 0x001_c000) >> 14;
        let crn = (iss & 0x000_3c00) >> 10;
        let rt = (iss & 0x000_03e0) >> 5;
        let crm = (iss & 0x000_001e) >> 1;
        let dir = iss & 0x000_0001;

        /*
        print!("iss=0x{:x}, res0=0b{:03b}, op0=0b{:02b}\n
                op2=0b{:03b}, op1=0b{:03b}, crn=0b{:04b}\n
                rt=0b{:05b}, crm=0b{:04b}, dir=0b{:b}\n",
                iss, res0, op0, op2, op1, crn, rt, crm, dir);
        */

        match (op0, op1, crn, crm, op2, dir) {
            //MRS <Xt>, CNTFRQ_EL0
            (0b11, 0b011, 0b1110, 0b0000, 0b000, 0b1) => {
                let reg_val = cntfrq_el0();
                stack.store_reg(rt as usize, reg_val);
                //skip faulting instruction, A64 instructions are always 32-bits
                stack.iret.elr_el1 += 4;
                return true;
            }
            //MRS <Xt>, CNTPCT_EL0
            (0b11, 0b011, 0b1110, 0b0000, 0b001, 0b1) => {
                let reg_val = cntpct_el0();
                stack.store_reg(rt as usize, reg_val);
                //skip faulting instruction, A64 instructions are always 32-bits
                stack.iret.elr_el1 += 4;
                return true;
            }
            //MRS <Xt>, CNTVCT_EL0
            (0b11, 0b011, 0b1110, 0b0000, 0b010, 0b1) => {
                let reg_val = cntvct_el0();
                stack.store_reg(rt as usize, reg_val);
                //skip faulting instruction, A64 instructions are always 32-bits
                stack.iret.elr_el1 += 4;
                return true;
            }
            _ => {}
        }

        false
    }
}

exception_stack!(synchronous_exception_at_el1_with_spx, |stack| {
    unsafe {
        if !pf_inner(
            stack,
            exception_code(stack.iret.esr_el1),
            "sync_exc_el1_spx",
        ) {
            crate::arch::device::serial::raw_fault_dump("sync el1 spx", stack);
            println!("Synchronous exception at EL1 with SPx");
            if exception_code(stack.iret.esr_el1) == 0b100101 {
                let far_el1 = far_el1();
                println!("FAR_EL1 = 0x{:08x}", far_el1);
            } else if exception_code(stack.iret.esr_el1) == 0b100100 {
                let far_el1 = far_el1();
                println!("USER FAR_EL1 = 0x{:08x}", far_el1);
            }
            stack.trace();
            loop {}
        }
    }
});
unsafe fn pf_inner(stack: &mut InterruptStack, ty: u8, from: &str) -> bool {
    unsafe {
        match ty {
            // "Data Abort taken from a lower Exception level"
            0b100100 => instr_data_abort_inner(stack, true, false, from),
            // "Data Abort taken without a change in Exception level"
            0b100101 => instr_data_abort_inner(stack, false, false, from),
            // "Instruction Abort taken from a lower Exception level"
            0b100000 => instr_data_abort_inner(stack, true, true, from),
            // "Instruction Abort taken without a change in Exception level"
            0b100001 => instr_data_abort_inner(stack, false, true, from),
            // "Trapped MSR, MRS or System instruction execution in AArch64 state"
            0b011000 => instr_trapped_msr_mrs_inner(stack, true, true, from),

            _ => return false,
        }
    }
}

exception_stack!(synchronous_exception_at_el0, |stack| {
    unsafe {
        let code = exception_code(stack.iret.esr_el1);
        match code {
            0b010101 => {
                let scratch = &stack.scratch;
                let sysnum = scratch.x8;
                let sysnum_yield = sysnum == ::syscall::number::SYS_YIELD;
                let mut token = CleanLockToken::new();
                let ret = syscall::syscall(
                    scratch.x8, scratch.x0, scratch.x1, scratch.x2, scratch.x3, scratch.x4,
                    scratch.x5, &mut token,
                );
                stack.scratch.x0 = ret;
                if sysnum_yield {
                    crate::context::signal::signal_handler(&mut token);
                }
                #[cfg(feature = "ctx_diag")]
                if sysnum == ::syscall::number::SYS_YIELD {
                    let c = crate::cpu_id().get() as usize;
                    if c < 8 {
                        crate::syscall::LAST_FRAME[c].store(stack as *const _ as usize, core::sync::atomic::Ordering::Relaxed);
                        crate::syscall::LAST_FRAME_V[c].store({ stack.scratch.x0 }, core::sync::atomic::Ordering::Relaxed);
                    }
                }
            }

            ty => {
                if !pf_inner(stack, ty as u8, "sync_exc_el0") {
                    let (esr, elr) = (stack.iret.esr_el1, stack.iret.elr_el1);
                    let signo = fault_signal(esr);
                    // Aborts and PC alignment report FAR_EL1; undefined instruction, BRK, FP
                    // exceptions and SP alignment report the PC.
                    let far = far_el1();
                    let addr = match exception_code(esr) {
                        0b100000 | 0b100100 | 0b100010 => far,
                        _ => elr,
                    };
                    if raise_fault_signal(signo, esr, addr) {
                        info!(
                            "EL0 fault: ESR {:#x} FAR {:#x} PC {:#x} -> signal {}",
                            esr, far, elr, signo
                        );
                        return;
                    }
                    error!(
                        "FATAL: Not an SVC induced synchronous exception (ty={:b})",
                        ty
                    );
                    let far_el1 = far_el1();
                    println!("FAR_EL1: {:#0x}", far_el1);
                    #[cfg(feature = "ctx_diag")]
                    for c in 0..4 {
                        crate::arch::device::serial::raw_print(format_args!(
                            "SYDIAG cpu{} last yield ret={:#x} b={:#x}\n",
                            c,
                            crate::syscall::LAST_YIELD[c].load(core::sync::atomic::Ordering::Relaxed),
                            crate::syscall::LAST_YIELD_B[c].load(core::sync::atomic::Ordering::Relaxed)
                        ));
                        crate::arch::device::serial::raw_print(format_args!(
                            "SYDIAG cpu{} last yield frame={:#x} x0w={:#x}\n",
                            c,
                            crate::syscall::LAST_FRAME[c].load(core::sync::atomic::Ordering::Relaxed),
                            crate::syscall::LAST_FRAME_V[c].load(core::sync::atomic::Ordering::Relaxed)
                        ));
                    }
                    #[cfg(feature = "ctx_diag")]
                    {
                        crate::syscall::ctxring::dump(60);
                        crate::arch::device::serial::raw_print(format_args!(
                            "SYDIAG now cpu={} frame={:#x} x0={:#x}\n",
                            crate::cpu_id().get(),
                            stack as *const _ as usize,
                            { stack.scratch.x0 }
                        ));
                    }
                    dump_el0_instruction(stack.iret.elr_el1);
                    //crate::debugger::debugger(None);
                    stack.trace();
                    excp_handler(Exception {
                        address: far_el1,
                        code: usize::from(code),
                    });
                }
            }
        }
    }
});

exception_stack!(unhandled_exception, |stack| {
    crate::arch::device::serial::raw_fault_dump("unhandled", stack);
    println!("Unhandled exception");
    stack.trace();
    loop {}
});

impl ArchIntCtx for InterruptStack {
    fn ip(&self) -> usize {
        self.iret.elr_el1
    }
    fn recover_and_efault(&mut self) {
        // Set the return value to nonzero to indicate usercopy failure (EFAULT), and emulate the
        // return instruction by setting the return pointer to the saved LR value.

        self.iret.elr_el1 = self.preserved.x30;
        self.scratch.x0 = 1;
    }
}

/// Translate the faulting EL0 PC through the user page tables (AT S1E1R:
/// the kernel's view, since EL0 code pages can be execute-only)
/// and print the physical address and the instruction word in memory there:
/// tells a stale instruction cache (word is the expected instruction) from a
/// page whose contents changed (zeros or garbage).
unsafe fn dump_el0_instruction(elr: usize) {
    let par: u64;
    unsafe {
        core::arch::asm!(
            "at s1e1r, {va}",
            "isb",
            "mrs {par}, par_el1",
            va = in(reg) elr,
            par = out(reg) par,
        );
    }
    if par & 1 != 0 {
        println!("EL0 PC {:#x}: not mapped (PAR_EL1 {:#x})", elr, par);
        return;
    }
    let pa = (par as usize & 0x0000_ffff_ffff_f000) | (elr & 0xfff);
    let virt = <crate::memory::RmmA as rmm::Arch>::phys_to_virt(rmm::PhysicalAddress::new(pa)).data();
    let word = unsafe { core::ptr::read_volatile(virt as *const u32) };
    println!(
        "EL0 PC {:#x} -> PA {:#x} (PAR_EL1 {:#x}): word in memory {:#010x}",
        elr, pa, par, word
    );
    unsafe { walk_ttbr0(elr) };
}

/// Walk TTBR0_EL1's tables by hand for `va` (4 KiB granule, 4 levels) and
/// print each descriptor: tells a stale TLB entry (walk differs from AT)
/// from wrong page table contents or a wrong TTBR0.
unsafe fn walk_ttbr0(va: usize) {
    let (ttbr0, ttbr1, tcr): (u64, u64, u64);
    unsafe {
        core::arch::asm!("mrs {0}, ttbr0_el1", out(reg) ttbr0);
        core::arch::asm!("mrs {0}, ttbr1_el1", out(reg) ttbr1);
        core::arch::asm!("mrs {0}, tcr_el1", out(reg) tcr);
    }
    println!("TTBR0_EL1 {:#x} TTBR1_EL1 {:#x} TCR_EL1 {:#x}", ttbr0, ttbr1, tcr);
    let mut table = (ttbr0 as usize) & 0x0000_ffff_ffff_f000;
    for level in 0..4 {
        let shift = 39 - 9 * level;
        let index = (va >> shift) & 0x1ff;
        let virt = <crate::memory::RmmA as rmm::Arch>::phys_to_virt(rmm::PhysicalAddress::new(
            table + index * 8,
        ))
        .data();
        let desc = unsafe { core::ptr::read_volatile(virt as *const u64) };
        println!("  L{} table {:#x}[{}] = {:#018x}", level, table, index, desc);
        if desc & 1 == 0 {
            println!("  L{}: invalid", level);
            return;
        }
        let next = (desc as usize) & 0x0000_ffff_ffff_f000;
        if level == 3 || desc & 2 == 0 {
            println!("  maps {:#x} -> {:#x} (block/page at L{})", va, next | (va & ((1 << shift) - 1)), level);
            return;
        }
        table = next;
    }
}
