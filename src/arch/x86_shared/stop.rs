use crate::{
    context,
    scheme::acpi,
    sync::CleanLockToken,
    syscall::io::{Io, Pio},
    time,
};

/// Physical (= virtual, the bootloader identity-maps runtime services via
/// SetVirtualAddressMap) address of the UEFI Runtime Services table, from the
/// bootloader's `EFI_RUNTIME_SERVICES` env var. 0 if not booted with UEFI.
static EFI_RUNTIME_SERVICES: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(0);

pub fn init_efi(env: &[u8]) {
    for line in core::str::from_utf8(env).unwrap_or("").lines() {
        if let Some(value) = line.strip_prefix("EFI_RUNTIME_SERVICES=") {
            let addr = usize::from_str_radix(value, 16).unwrap_or(0);
            EFI_RUNTIME_SERVICES.store(addr, core::sync::atomic::Ordering::Relaxed);
        }
    }
}

/// Reset through UEFI ResetSystem, as Linux does first on EFI machines. The
/// Surface Pro 3 ignores the 8042, 0xCF9 and triple-fault resets (Linux needs
/// `reboot=efi` there). Runtime services expect the identity mapping the
/// bootloader gave them, so map low memory 1:1 into the lower half of the
/// current address space first (we never return to it).
/// Stand-in for gBS->LocateProtocol during ResetSystem (see efi_reset).
#[cfg(target_arch = "x86_64")]
extern "efiapi" fn efi_locate_protocol_stub(_guid: usize, _reg: usize, _iface: usize) -> usize {
    0x8000_0000_0000_000E // EFI_NOT_FOUND
}

#[cfg(target_arch = "x86_64")]
unsafe fn efi_reset() {
    use crate::memory::{allocate_frame, PhysicalAddress, RmmA, RmmArch};

    let rt = EFI_RUNTIME_SERVICES.load(core::sync::atomic::Ordering::Relaxed);
    if rt == 0 {
        return;
    }
    println!("Reset with EFI ResetSystem (runtime services at {:#x})", rt);

    unsafe {
        core::arch::asm!("cli");

        // 0..16 GiB with 2 MiB pages: supervisor, writable, executable.
        const GIB: usize = 16;
        println!("efi: building identity map");
        let Some(pdpt) = allocate_frame(true) else {
            println!("efi: no frame for PDPT");
            return;
        };
        let pdpt_virt = RmmA::phys_to_virt(pdpt.base()).data() as *mut u64;
        for g in 0..GIB {
            let Some(pd) = allocate_frame(true) else {
                return;
            };
            let pd_virt = RmmA::phys_to_virt(pd.base()).data() as *mut u64;
            for i in 0..512usize {
                // Present | Writable | Page Size (2 MiB)
                pd_virt.add(i).write((((g * 512 + i) as u64) << 21) | 0x83);
            }
            pdpt_virt.add(g).write(pd.base().data() as u64 | 0x3);
            if g == 0 {
                // The SP3 firmware's ResetSystem calls
                // gBS->LocateProtocol (`call [gBS+0x140]`) although gBS is
                // NULL after ExitBootServices, then resets via GPIO setup and
                // 0xCF9. Map virtual page 0 to a page whose +0x140 slot points
                // to a stub returning EFI_NOT_FOUND, so it skips that call and
                // finishes its own reset sequence. The rest of the first
                // 2 MiB stays identity-mapped (4 KiB pages).
                let (Some(pt), Some(fake)) = (allocate_frame(true), allocate_frame(true)) else {
                    return;
                };
                let fake_virt = RmmA::phys_to_virt(fake.base()).data() as *mut u64;
                fake_virt
                    .add(0x140 / 8)
                    .write(efi_locate_protocol_stub as usize as u64);
                let pt_virt = RmmA::phys_to_virt(pt.base()).data() as *mut u64;
                pt_virt.write(fake.base().data() as u64 | 0x3);
                for i in 1..512usize {
                    pt_virt.add(i).write(((i as u64) << 12) | 0x3);
                }
                pd_virt.write(pt.base().data() as u64 | 0x3);
            }
        }

        // Use a private PML4: kernel half copied from the current one, lower
        // half = the identity map. Patching the current process's PML4 made
        // a firmware fault fatal (the dying process's address space teardown
        // panicked on the identity entries: "frame 0x0 is reserved").
        let cr3: u64;
        core::arch::asm!("mov {}, cr3", out(reg) cr3);
        let cur_pml4 = RmmA::phys_to_virt(PhysicalAddress::new(
            (cr3 & 0x000F_FFFF_FFFF_F000) as usize,
        ))
        .data() as *const u64;
        let Some(new_pml4) = allocate_frame(true) else {
            println!("efi: no frame for PML4");
            return;
        };
        let new_pml4_virt = RmmA::phys_to_virt(new_pml4.base()).data() as *mut u64;
        for i in 256..512usize {
            new_pml4_virt.add(i).write(cur_pml4.add(i).read());
        }
        new_pml4_virt.write(pdpt.base().data() as u64 | 0x3);
        core::arch::asm!("mov cr3, {}", in(reg) new_pml4.base().data() as u64);
        println!("efi: identity map active");

        // EFI_RUNTIME_SERVICES: 24-byte header, then 10 function pointers
        // before ResetSystem.
        let reset_ptr = core::ptr::read_volatile((rt + 24 + 10 * 8) as *const usize);
        println!("efi: ResetSystem at {:#x}", reset_ptr);
        if reset_ptr == 0 {
            return;
        }
        // On the SP3 the firmware took a #GP inside ResetSystem when called
        // on the syscall stack. UEFI code may use SSE (movaps on the stack):
        // call it on a 16-byte aligned stack of its own, with the 32-byte
        // shadow space of the MS x64 ABI, and with CR0.TS clear.
        #[repr(C, align(16))]
        struct EfiStack([u8; 64 * 1024]);
        static mut EFI_STACK: EfiStack = EfiStack([0; 64 * 1024]);
        let top = (core::ptr::addr_of_mut!(EFI_STACK) as usize + 64 * 1024) & !0xF;
        println!("efi: calling ResetSystem on stack {:#x}", top);
        core::arch::asm!(
            "clts",
            "mov r12, rsp",
            "mov rsp, {stack}",
            "sub rsp, 32",
            "call {f}",
            "mov rsp, r12",
            stack = in(reg) top,
            f = in(reg) reset_ptr,
            in("rcx") 0u64, // EfiResetCold
            in("rdx") 0u64, // EFI_SUCCESS
            in("r8") 0u64,  // no data
            in("r9") 0u64,
            out("r12") _,
            clobber_abi("efiapi"),
        );
        // Back on our own address space for the fallbacks.
        core::arch::asm!("mov cr3, {}", in(reg) cr3);
        println!("efi: ResetSystem returned");
    }
}

pub unsafe fn kreset() -> ! {
    unsafe {
        crate::devices::graphical_debug::reenable();
        println!("kreset: starting");
        info!("kreset");

        #[cfg(target_arch = "x86_64")]
        efi_reset();

        // 8042 reset, if there is an 8042. Machines without one (Surface
        // Pro 3) read 0xFF from port 0x64, the input-buffer-full bit never
        // clears, and waiting for it hung every reboot.
        {
            let mut port = Pio::<u8>::new(0x64);
            if port.read() != 0xFF {
                println!("Reset with 8042");
                let mut tries = 0u32;
                while port.readf(2) && tries < 1_000_000 {
                    tries += 1;
                    core::hint::spin_loop();
                }
                port.write(0xFE);
                for _ in 0..10_000_000u32 {
                    core::hint::spin_loop();
                }
            }
        }

        println!("kreset: 8042 done, trying 0xCF9");
        // PCH/chipset reset control register (also what the SP3's FADT
        // RESET_REG names): 0x06 = full reset with CPU reset.
        {
            println!("Reset with port 0xCF9");
            let mut port = Pio::<u8>::new(0xCF9);
            port.write(0x02);
            for _ in 0..1_000u32 {
                core::hint::spin_loop();
            }
            port.write(0x06);
            for _ in 0..10_000_000u32 {
                core::hint::spin_loop();
            }
        }

        println!("kreset: 0xCF9 had no effect, triple fault");
        emergency_reset();
    }
}

#[cfg(target_arch = "x86")]
pub unsafe fn emergency_reset() -> ! {
    unsafe {
        // Use triple fault to guarantee reset
        core::arch::asm!(
            "
        cli
        sidt [esp+16]
        // set IDT limit to zero
        mov word ptr [esp+16], 0
        lidt [esp+16]
        int $3
    ",
            options(noreturn)
        );
    }
}

#[cfg(target_arch = "x86_64")]
pub unsafe fn emergency_reset() -> ! {
    unsafe {
        // Use triple fault to guarantee reset
        core::arch::asm!(
            "
        cli
        sidt [rsp+16]
        // set IDT limit to zero
        mov word ptr [rsp+16], 0
        lidt [rsp+16]
        int $3
    ",
            options(noreturn)
        );
    }
}

fn userspace_acpi_shutdown(token: &mut CleanLockToken) {
    if cfg!(not(feature = "acpi")) {
        return;
    }

    info!("Notifying any potential ACPI driver");
    // Tell whatever driver that handles ACPI, that it should enter the S5 state (i.e.
    // shutdown).
    if !acpi::register_kstop(token) {
        // There was no context to switch to.
        info!("No ACPI driver was alive to handle shutdown.");
        return;
    }
    info!("Waiting one second for ACPI driver to run the shutdown sequence.");
    let initial = time::monotonic(token);

    // Since this driver is a userspace process, and we do not use any magic like directly
    // context switching, we have to wait for the userspace driver to complete, with a timeout.
    //
    // We switch context, and wait for one second.
    loop {
        // TODO: Switch directly to whichever process is handling the kstop pipe. We would add an
        // event flag like EVENT_DIRECT, which has already been suggested for IRQs.
        // TODO: Waitpid with timeout? Because, what if the ACPI driver would crash?
        let _ = context::switch(token);

        let current = time::monotonic(token);
        if current - initial > time::NANOS_PER_SEC {
            info!("Timeout reached, thus falling back to other shutdown methods.");
            return;
        }
    }
}

pub unsafe fn kstop(token: &mut CleanLockToken) -> ! {
    unsafe {
        crate::devices::graphical_debug::reenable();
        info!("Running kstop()");

        userspace_acpi_shutdown(token);

        // Magic shutdown code for bochs and qemu (older versions).
        for c in "Shutdown".bytes() {
            let port = 0x8900;
            println!("Shutdown with outb(0x{:X}, '{}')", port, c as char);
            Pio::<u8>::new(port).write(c);
        }

        // Magic shutdown using qemu default ACPI method
        {
            let port = 0x604;
            let data = 0x2000;
            println!("Shutdown with outb(0x{:X}, 0x{:X})", port, data);
            Pio::<u16>::new(port).write(data);
        }

        // Magic code for VMWare. Also a hard lock.
        println!("Shutdown with cli hlt");
        loop {
            core::arch::asm!("cli; hlt");
        }
    }
}
