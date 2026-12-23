use fdt::properties::{values::StringList, PHandle};
use rmm::PhysicalAddress;
use spin::Mutex;
use syscall::MmioPtr;

use crate::{
    devices::{serial::SerialKind, uart_16550, uart_cadence, uart_meson, uart_pl011, uart_tegra_tcu},
    dtb::{diag_uart_node, diag_uart_params, diag_uart_range, Fdt, FdtNode},
    memory::{RmmA, RmmArch},
};

pub static COM1: Mutex<SerialKind> = Mutex::new(SerialKind::NotPresent);

const MESON_UART_REGISTER_SIZE: usize = 0x18;
const MESON_XTAL_HZ: u32 = 24_000_000;

fn stdout_baud(dtb: &Fdt<'_>) -> Option<u32> {
    let params = diag_uart_params(dtb)?;
    let digits = params
        .as_bytes()
        .iter()
        .take_while(|byte| byte.is_ascii_digit())
        .count();
    params.get(..digits)?.parse().ok()
}

fn named_clock_rate(dtb: &Fdt<'_>, node: FdtNode<'_>, name: &str) -> Option<u32> {
    // Initial Meson support only handles clocks whose provider exposes a
    // fixed rate directly through clock-frequency. It does not evaluate
    // outputs from programmable clock controllers.
    let names = node
        .raw_property("clock-names")?
        .as_value::<StringList>()
        .ok()?;
    let clocks = node.raw_property("clocks")?;
    let mut cells = clocks
        .value
        .as_chunks::<4>()
        .0
        .iter()
        .map(|cell| u32::from_be_bytes(*cell));

    for clock_name in names {
        let provider = dtb.root().resolve_phandle(PHandle::new(cells.next()?))?;
        let argument_cells = provider
            .raw_property("#clock-cells")
            .and_then(|property| property.as_value::<u32>().ok())?;

        if clock_name == name {
            return provider
                .raw_property("clock-frequency")
                .and_then(|property| property.as_value::<u32>().ok());
        }

        for _ in 0..argument_cells {
            cells.next()?;
        }
    }

    None
}

#[cfg_attr(not(dtb), expect(dead_code))]
pub unsafe fn init_early(dtb: &Fdt<'_>) {
    unsafe {
        if !matches!(*COM1.lock(), SerialKind::NotPresent) {
            // Hardcoded UART
            return;
        }

        crate::devices::uart_tegra_tcu::early_puts(if dtb.root().chosen().stdout().is_none() {
            "I0 no stdout\r\n"
        } else {
            "I0 has stdout\r\n"
        });
        crate::devices::uart_tegra_tcu::early_puts(if diag_uart_range(dtb).is_none() {
            "I1 no range\r\n"
        } else {
            "I1 range\r\n"
        });
        if dtb.root().chosen().stdout().is_none() {
            if let Some(port) = tegra194_tcu(dtb) {
                *COM1.lock() = SerialKind::Tcu(port);
                return;
            }
        }

        if let Some((phys, size, skip_init, cts, compatible)) = diag_uart_range(dtb) {
            let virt = RmmA::phys_to_virt(phys).data();
            let reg_io_width = diag_uart_node(dtb)
                .and_then(|node| node.raw_property("reg-io-width"))
                .and_then(|prop| prop.as_value::<u32>().ok());
            let serial_opt = if compatible.compatible_with("arm,pl011") {
                let mut serial_port = uart_pl011::SerialPort::new(virt, cts);
                if !skip_init {
                    serial_port.init(false);
                }
                Some(SerialKind::Pl011(serial_port))
            } else if compatible.compatible_with("fsl,ns16550") {
                if reg_io_width == Some(4) {
                    let mut serial_port = uart_16550::SerialPort::<MmioPtr<u32>>::new(virt);
                    if !skip_init {
                        serial_port.init_preserve_baud();
                    }
                    Some(SerialKind::Ns16550u32(serial_port))
                } else {
                    let mut serial_port = uart_16550::SerialPort::<MmioPtr<u8>>::new(virt);
                    if !skip_init {
                        serial_port.init_preserve_baud();
                    }
                    #[cfg(target_arch = "aarch64")]
                    crate::arch::aarch64::device::serial::set_raw_ns16550_u8(virt);
                    Some(SerialKind::Ns16550u8(serial_port))
                }
            } else if compatible.compatible_with("ns16550a") {
                if cfg!(target_arch = "riscv64") || reg_io_width == Some(1) {
                    //TODO: get actual register size from device tree
                    let mut serial_port = uart_16550::SerialPort::<MmioPtr<u8>>::new(virt);
                    if !skip_init {
                        let _ = serial_port.init();
                    }
                    Some(SerialKind::Ns16550u8(serial_port))
                } else {
                    //TODO: get actual register size from device tree
                    let mut serial_port = uart_16550::SerialPort::<MmioPtr<u32>>::new(virt);
                    if !skip_init {
                        let _ = serial_port.init();
                    }
                    Some(SerialKind::Ns16550u32(serial_port))
                }
            } else if compatible.compatible_with("xlnx,xuartps")
                || compatible.compatible_with("cdns,uart-r1p12")
                || compatible.compatible_with("cdns,uart-r1p8")
            {
                // Zynq / ZynqMP (Ultra96): the firmware set the baud rate.
                let mut serial_port = uart_cadence::SerialPort::new(virt);
                if !skip_init {
                    serial_port.init();
                }
                Some(SerialKind::Cadence(serial_port))
            } else if compatible.compatible_with("nvidia,tegra186-combined-uart") {
                // Tegra TCU: reg = <tx mailbox>, <rx mailbox>, <HSP block>; the firmware owns the setup.
                let rx_phys = diag_uart_node(dtb).and_then(|node| {
                    let region = node.reg()?.iter::<usize, usize>().nth(1)?.ok()?;
                    crate::dtb::translate_mmio_address(dtb, &node, &region)
                });
                match rx_phys {
                    Some(rx) => {
                        let rx_virt = RmmA::phys_to_virt(PhysicalAddress::new(rx)).data();
                        #[cfg(target_arch = "aarch64")]
                        crate::arch::aarch64::device::serial::set_tcu_rx(rx_virt);
                        Some(SerialKind::Tcu(uart_tegra_tcu::SerialPort::new(virt, rx_virt)))
                    }
                    None => {
                        warn!("Tegra TCU node has no RX mailbox");
                        None
                    }
                }
            } else if compatible.compatible_with("snps,dw-apb-uart") {
                //TODO: get actual register size from device tree
                let mut serial_port = uart_16550::SerialPort::<MmioPtr<u32>>::new(virt);
                if !skip_init {
                    let _ = serial_port.init();
                }
                Some(SerialKind::Ns16550u32(serial_port))
            } else if uart_meson::is_compatible(compatible) {
                if size < MESON_UART_REGISTER_SIZE || !virt.is_multiple_of(size_of::<u32>()) {
                    warn!(
                        "invalid Meson UART MMIO range at {:#X}, size {:#X}",
                        virt, size
                    );
                    return;
                }

                let Some(node) = crate::dtb::diag_uart_node(dtb) else {
                    warn!("diagnostic UART disappeared while parsing DTB");
                    return;
                };
                let fifo_size = node
                    .raw_property("fifosize")
                    .or_else(|| node.raw_property("fifo-size"))
                    .and_then(|property| property.as_value::<u32>().ok())
                    .filter(|&value| (1..=256).contains(&value))
                    .unwrap_or(64);
                let baud_rate = stdout_baud(dtb)
                    .filter(|&value| value != 0)
                    .unwrap_or(115_200);
                let Some(variant) = uart_meson::ClockVariant::from_compatible(compatible) else {
                    warn!("unsupported Meson UART compatible {:?}", compatible);
                    return;
                };
                let clock_name = if uart_meson::uses_vendor_clock_binding(compatible) {
                    "clk_uart"
                } else {
                    "baud"
                };
                let Some(clock_rate) = named_clock_rate(dtb, node, clock_name) else {
                    warn!(
                        "Meson UART {:?} requires a {:?} clock",
                        compatible, clock_name
                    );
                    return;
                };
                if clock_rate != MESON_XTAL_HZ {
                    warn!(
                        "Meson UART {:?} clock is {} Hz, expected {} Hz",
                        compatible, clock_rate, MESON_XTAL_HZ
                    );
                    return;
                }
                // SAFETY: diag_uart_range translated and validated the DT MMIO
                // range, and this branch only accepts Meson UART compatibles.
                let mut serial_port =
                    uart_meson::SerialPort::new(virt, baud_rate, variant, fifo_size, skip_init);
                if !skip_init {
                    serial_port.init_early();
                }
                Some(SerialKind::Meson(serial_port))
            } else {
                None
            };
            match serial_opt {
                Some(serial) => {
                    *COM1.lock() = serial;
                    info!("UART {:?} at {:#X} size {:#X}", compatible, virt, size);
                }
                None => {
                    warn!(
                        "UART {:?} at {:#X} size {:#X}: no driver found",
                        compatible, virt, size
                    );
                }
            }
        }
    }
}

/// Tegra194 TCU (no `reg`): `mboxes` name two HSP shared mailboxes ("rx"/"tx"), each as <&hsp type index>
/// where bit 31 of the index marks the transmit direction. Shared mailbox N sits at HSP base + 0x10000 + N * 0x8000.
fn tegra194_tcu(dtb: &Fdt<'_>) -> Option<uart_tegra_tcu::SerialPort> {
    let dbg = uart_tegra_tcu::early_puts;
    let node = dtb
        .root()
        .all_nodes()
        .map(|(_, n)| n)
        .find(|n| {
            n.property::<fdt::properties::Compatible>()
                .is_some_and(|c| c.compatible_with("nvidia,tegra194-tcu"))
        });
    dbg(if node.is_some() { "T1 node\r\n" } else { "T1 no tcu node\r\n" });
    if node.is_none() {
        for (_, n) in dtb.root().all_nodes() {
            if n.name().name.contains("serial") || n.name().name.contains("tcu") || n.name().name.contains("hsp") || n.name().name.contains("uart") {
                dbg("T? ");
                dbg(n.name().name);
                dbg("\r\n");
            }
        }
    }
    let node = node?;
    let names = node.raw_property("mbox-names")?.as_value::<StringList>().ok()?;
    let mut cells = node
        .raw_property("mboxes")?
        .value
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_be_bytes(*c));
    let (mut tx, mut rx) = (None, None);
    for name in names {
        let hsp = dtb.root().resolve_phandle(PHandle::new(cells.next()?))?;
        let _ty = cells.next()?;
        let index = cells.next()? & 0x7fff_ffff;
        let region = hsp.reg()?.iter::<usize, usize>().next()?.ok()?;
        let base = crate::dtb::translate_mmio_address(dtb, &hsp, &region)?;
        let phys = base + 0x10000 + index as usize * 0x8000;
        let virt = RmmA::phys_to_virt(PhysicalAddress::new(phys)).data();
        match name {
            "tx" => tx = Some(virt),
            "rx" => rx = Some(virt),
            _ => {}
        }
    }
    let (tx, rx) = (tx?, rx?);
    #[cfg(target_arch = "aarch64")]
    crate::arch::aarch64::device::serial::set_tcu_rx(rx);
    Some(uart_tegra_tcu::SerialPort::new(tx, rx))
}
