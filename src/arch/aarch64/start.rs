//! This function is where the kernel sets up IRQ handlers
//! It is incredibly unsafe, and should be minimal in nature
//! It must create the IDT with the correct entries, those entries are
//! defined in other files inside of the `arch` module
use core::{arch::naked_asm, cell::SyncUnsafeCell, slice};

use crate::{
    allocator,
    arch::{device, paging},
    context::context::Kstack,
    devices::graphical_debug,
    dtb,
    startup::KernelArgs,
};

/// Test of zero values in BSS.
static mut BSS_TEST_ZERO: usize = 0;
/// Test of non-zero values in data.
static mut DATA_TEST_NONZERO: usize = 0xFFFF_FFFF_FFFF_FFFF;

#[repr(C, align(16))]
struct StackAlign<T>(T);

static STACK: SyncUnsafeCell<StackAlign<[u8; 128 * 1024]>> =
    SyncUnsafeCell::new(StackAlign([0; 128 * 1024]));

// FIXME use extern "custom"
#[unsafe(naked)]
#[unsafe(no_mangle)]
extern "C" fn kstart() {
    naked_asm!("
        // BSS should already be zero
        adrp x9, {bss_test_zero}
        ldr x9, [x9, :lo12:{bss_test_zero}]
        cbnz x9, .Lkstart_crash
        adrp x9, {data_test_nonzero}
        ldr x9, [x9, :lo12:{data_test_nonzero}]
        cbz x9, .Lkstart_crash

        adrp x1, {stack}
        add x1, x1, :lo12:{stack}
        mov x2, {stack_size}-16
        add sp, x1, x2

        // Setup interrupt handlers
        ldr x9, =exception_vector_base
        msr vbar_el1, x9

        // Don't trap FP/SIMD at EL1/EL0 (CPACR_EL1.FPEN = 0b11). Firmware
        // entered at EL1 (edk2 on QEMU) leaves this enabled, but when the
        // bootloader drops from EL2 itself (U-Boot, QEMU virtualization=on)
        // CPACR_EL1 is at its reset value and the first fp_save traps.
        // Secondary CPUs copy this value (cpu::boot).
        mrs x9, cpacr_el1
        orr x9, x9, #(3 << 20)
        msr cpacr_el1, x9
        isb

        mov lr, 0
        b {start}

    .Lkstart_crash:
        mov x9, 0
        br x9
    ",
        bss_test_zero = sym BSS_TEST_ZERO,
        data_test_nonzero = sym DATA_TEST_NONZERO,
        stack = sym STACK,
        stack_size = const size_of_val(&STACK),
        start = sym start,
    );
}

/// The entry to Rust, all things must be initialized
unsafe extern "C" fn start(args_ptr: *const KernelArgs) -> ! {
    unsafe {
        crate::devices::uart_tegra_tcu::early_puts("\r\nK0 kernel entry\r\n");
        let bootstrap = {
            let args = args_ptr.read();
            crate::devices::uart_tegra_tcu::early_puts("K1 args read\r\n");

            // Set up graphical debug
            graphical_debug::init(args.env());

            // Get hardware descriptor data
            //TODO: use env {DTB,RSDT}_{BASE,SIZE}?
            let hwdesc_data = if args.hwdesc_base != 0 {
                Some(slice::from_raw_parts(
                    (crate::PHYS_OFFSET + args.hwdesc_base as usize) as *const u8,
                    args.hwdesc_size as usize,
                ))
            } else {
                None
            };

            let dtb_res = args.dtb();
            crate::devices::uart_tegra_tcu::early_puts(if dtb_res.is_ok() { "K2 dtb ok\r\n" } else { "K2 dtb ERR\r\n" });

            // Try to find serial port prior to logging
            if let Ok((dtb, _)) = &dtb_res {
                dtb::serial::init_early(dtb);
                crate::devices::uart_tegra_tcu::early_puts(
                    if matches!(*dtb::serial::COM1.lock(), crate::devices::serial::SerialKind::Tcu(_)) {
                        "K3 COM1=TCU\r\n"
                    } else {
                        "K3 COM1 not TCU\r\n"
                    },
                );
            }

            if let Ok((dtb, _)) = &dtb_res {
                use crate::devices::uart_tegra_tcu::early_puts as p;
                let mut n = 0;
                for (depth, node) in dtb.root().all_nodes() {
                    n += 1;
                    if n > 400 {
                        break;
                    }
                    for _ in 0..depth {
                        p(" ");
                    }
                    p(node.name().name);
                    p("\r\n");
                }
            }

            info!("Redox OS starting...");
            args.print();

            // Initialize RMM
            let bump_allocator = crate::startup::memory::init(&args, None, None);
            crate::devices::uart_tegra_tcu::early_puts("K5 mem init\r\n");
            crate::devices::uart_tegra_tcu::probe_hsp("kernel start");

            // Initialize paging
            paging::init();
            crate::devices::uart_tegra_tcu::early_puts("K6 paging\r\n");

            let mut mapper = rmm::PageMapper::current(rmm::TableKind::Kernel, bump_allocator);
            #[cfg(feature = "acpi")]
            {
                use crate::acpi;
                acpi::init_before_mem(args.acpi_rsdp(), &mut mapper);
            }

            crate::memory::init_mm(mapper.allocator_mut());

            crate::arch::misc::init(crate::cpu_set::LogicalCpuId::new(0));

            // Setup kernel heap
            allocator::init();
            crate::devices::uart_tegra_tcu::early_puts("K7 heap\r\n");

            // Activate memory logging
            crate::log::init();
            crate::devices::uart_tegra_tcu::early_puts("K8 log\r\n");

            // Initialize devices
            match dtb_res {
                Ok((dtb, _)) => {
                    dtb::init(hwdesc_data.map(|slice| (slice.as_ptr() as usize, slice.len())));
                    device::init_devicetree(&dtb);
                }
                Err(err) => {
                    dtb::init(None);
                    warn!("failed to parse DTB: {}", err);

                    #[cfg(feature = "acpi")]
                    {
                        crate::acpi::init_after_mem();
                    }
                }
            }

            crate::devices::uart_tegra_tcu::early_puts("K9 devices\r\n");
            #[cfg(feature = "bringup_halt")]
            bringup_halt();

            args.bootstrap()
        };

        // TODO: use stack
        crate::startup::kmain(
            bootstrap,
            Kstack::new(None).expect("failed to allocate stack"),
        );
    }
}

#[repr(C, packed)]
#[allow(unused)]
pub struct KernelArgsAp {
    cpu_id: u64,
    page_table: u64,
    stack_start: u64,
    stack_end: u64,
}

/// Entry to rust for an AP
#[allow(unused)]
pub unsafe extern "C" fn kstart_ap(_args_ptr: *const KernelArgsAp) -> ! {
    loop {}
}

/// Jetson bring-up: show diagnostics on the framebuffer log, hold ~90 s, then PSCI SYSTEM_RESET.
#[cfg(feature = "bringup_halt")]
fn bringup_halt() {
    let (mair, sctlr, el, midr, mpidr): (u64, u64, u64, u64, u64);
    unsafe {
        core::arch::asm!("mrs {}, mair_el1", out(reg) mair);
        core::arch::asm!("mrs {}, sctlr_el1", out(reg) sctlr);
        core::arch::asm!("mrs {}, CurrentEL", out(reg) el);
        core::arch::asm!("mrs {}, midr_el1", out(reg) midr);
        core::arch::asm!("mrs {}, mpidr_el1", out(reg) mpidr);
    }
    let tx = crate::PHYS_OFFSET + 0x0c16_8000; // AON HSP shared mailbox 1 (Linux DT: tcu mbox-names "tx")
    let rx = crate::PHYS_OFFSET + 0x03c1_0000; // top0 HSP shared mailbox 0 ("rx")
    let (txw, rxw) = unsafe {
        (
            core::ptr::read_volatile(tx as *const u32),
            core::ptr::read_volatile(rx as *const u32),
        )
    };
    let com1 = match &*crate::dtb::serial::COM1.lock() {
        crate::devices::serial::SerialKind::NotPresent => "none",
        crate::devices::serial::SerialKind::Tcu(_) => "tcu",
        _ => "other",
    };
    println!("JETSON: MAIR={:#x} SCTLR={:#x} EL={:#x} MIDR={:#x} MPIDR={:#x}", mair, sctlr, el, midr, mpidr);
    println!("JETSON: TXmbox={:#010x} RXmbox={:#010x} COM1={}", txw, rxw, com1);
    // Try the raw write again with the kernel's own page tables and report what the mailbox looks like after.
    crate::devices::uart_tegra_tcu::early_puts("K4 bringup_halt\r\n");
    let txw2 = unsafe { core::ptr::read_volatile(tx as *const u32) };
    println!("JETSON: TXmbox after write={:#010x}", txw2);
    let (freq, start): (u64, u64);
    unsafe {
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq);
        core::arch::asm!("mrs {}, cntpct_el0", out(reg) start);
    }
    loop {
        let now: u64;
        unsafe { core::arch::asm!("mrs {}, cntpct_el0", out(reg) now) };
        if now.wrapping_sub(start) > freq.saturating_mul(90) {
            break;
        }
        core::hint::spin_loop();
    }
    let _ = crate::arch::device::psci::system_reset();
    loop {
        core::hint::spin_loop();
    }
}
