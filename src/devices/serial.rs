use syscall::MmioPtr;
#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
use syscall::Pio;

use crate::{
    devices::{uart_16550, uart_cadence, uart_meson, uart_pl011, uart_tegra_tcu},
    scheme::debug::{debug_input, debug_notify},
    sync::CleanLockToken,
};

#[allow(dead_code)]
pub enum SerialKind {
    NotPresent,
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    Ns16550Pio(uart_16550::SerialPort<Pio<u8>>),
    Ns16550u8(uart_16550::SerialPort<MmioPtr<u8>>),
    Ns16550u32(uart_16550::SerialPort<MmioPtr<u32>>),
    Meson(uart_meson::SerialPort),
    Pl011(uart_pl011::SerialPort),
    Cadence(uart_cadence::SerialPort),
    Tcu(uart_tegra_tcu::SerialPort),
}

impl SerialKind {
    #[cfg(target_arch = "aarch64")]
    pub fn init_full(&mut self) -> Result<(), ()> {
        match self {
            Self::NotPresent => Err(()),
            Self::Meson(inner) => inner.init_full(),
            _ => Ok(()),
        }
    }

    #[cfg(target_arch = "aarch64")]
    pub fn enable_irq(&mut self) {
        match self {
            Self::NotPresent => {}
            #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
            Self::Ns16550Pio(inner) => inner.enable_irq(),
            Self::Ns16550u8(inner) => inner.enable_irq(),
            Self::Ns16550u32(inner) => inner.enable_irq(),
            Self::Meson(inner) => inner.enable_irq(),
            Self::Pl011(inner) => inner.enable_irq(),
            Self::Cadence(inner) => inner.enable_irq(),
            Self::Tcu(inner) => inner.enable_irq(),
        }
    }

    pub fn receive(&mut self, token: &mut CleanLockToken) {
        //TODO: make PL011 receive work the same way as NS16550
        match self {
            Self::NotPresent => {}
            #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
            Self::Ns16550Pio(inner) => {
                while let Some(c) = inner.receive() {
                    debug_input(c, token);
                }
                debug_notify(token);
            }
            Self::Ns16550u8(inner) => {
                while let Some(c) = inner.receive() {
                    debug_input(c, token);
                }
                debug_notify(token);
            }
            Self::Ns16550u32(inner) => {
                while let Some(c) = inner.receive() {
                    debug_input(c, token);
                }
                debug_notify(token);
            }
            Self::Meson(inner) => inner.receive(token),
            Self::Pl011(inner) => inner.receive(token),
            Self::Cadence(inner) => inner.receive(token),
            Self::Tcu(inner) => inner.receive(token),
        }
    }

    pub fn write(&mut self, buf: &[u8]) {
        match self {
            Self::NotPresent => {}
            #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
            Self::Ns16550Pio(inner) => inner.write(buf),
            Self::Ns16550u8(inner) => inner.write(buf),
            Self::Ns16550u32(inner) => inner.write(buf),
            Self::Meson(inner) => inner.write(buf),
            Self::Pl011(inner) => inner.write(buf),
            Self::Cadence(inner) => inner.write(buf),
            Self::Tcu(inner) => inner.write(buf),
        }
    }
}

// Required for use in static mutex
unsafe impl Send for SerialKind {}
