//! Cadence UART (Xilinx "xuartps"), the UART of Zynq-7000 and Zynq
//! UltraScale+ MPSoC (e.g. the Ultra96-V2 console, UART1 at 0xff010000).
//!
//! Register layout from the Zynq UltraScale+ MPSoC Technical Reference
//! Manual (UG1085), UART chapter. The firmware (FSBL / U-Boot) has already
//! set the baud rate and frame format, so `init` only (re)enables the
//! receiver and transmitter and never touches the baud rate generator.

use core::ptr;

use crate::{
    scheme::debug::{debug_input, debug_notify},
    sync::CleanLockToken,
};

const CR: usize = 0x00; // Control
const IER: usize = 0x08; // Interrupt enable
const IDR: usize = 0x0C; // Interrupt disable
const ISR: usize = 0x14; // Channel interrupt status (write 1 to clear)
const RXTOUT: usize = 0x1C; // Receiver timeout
const RXWM: usize = 0x20; // Receiver FIFO trigger level
const SR: usize = 0x2C; // Channel status
const FIFO: usize = 0x30; // TX/RX FIFO

// CR
const CR_RX_EN: u32 = 1 << 2;
const CR_RX_DIS: u32 = 1 << 3;
const CR_TX_EN: u32 = 1 << 4;
const CR_TX_DIS: u32 = 1 << 5;

// SR
const SR_REMPTY: u32 = 1 << 1;
const SR_TEMPTY: u32 = 1 << 3;
const SR_TFUL: u32 = 1 << 4;

// IER / IDR / ISR
const INT_RTRIG: u32 = 1 << 0;
const INT_TIMEOUT: u32 = 1 << 8;
const INT_ALL: u32 = 0x1FFF;

pub struct SerialPort {
    base: usize,
}

impl SerialPort {
    pub const fn new(base: usize) -> Self {
        Self { base }
    }

    fn read(&self, reg: usize) -> u32 {
        unsafe { ptr::read_volatile((self.base + reg) as *const u32) }
    }

    fn write_reg(&self, reg: usize, value: u32) {
        unsafe { ptr::write_volatile((self.base + reg) as *mut u32, value) }
    }

    /// Enable RX and TX, keeping the firmware's baud rate and frame format.
    pub fn init(&mut self) {
        let cr = self.read(CR) & !(CR_RX_DIS | CR_TX_DIS);
        self.write_reg(CR, cr | CR_RX_EN | CR_TX_EN);
    }

    pub fn enable_irq(&mut self) {
        // Interrupt on every received byte, or after 4 idle character times.
        self.write_reg(IDR, INT_ALL);
        self.write_reg(RXWM, 1);
        self.write_reg(RXTOUT, 4);
        self.drain();
        self.write_reg(ISR, INT_ALL);
        self.write_reg(IER, INT_RTRIG | INT_TIMEOUT);
    }

    fn drain(&mut self) {
        for _ in 0..256 {
            if self.read(SR) & SR_REMPTY != 0 {
                break;
            }
            let _ = self.read(FIFO);
        }
    }

    pub fn receive(&mut self, token: &mut CleanLockToken) {
        let status = self.read(ISR);
        for _ in 0..256 {
            if self.read(SR) & SR_REMPTY != 0 {
                break;
            }
            let c = self.read(FIFO) as u8;
            if c != 0 {
                debug_input(c, token);
            }
        }
        // Clear what was pending when we started; new bytes re-raise it.
        self.write_reg(ISR, status);
        debug_notify(token);
    }

    pub fn send(&mut self, byte: u8) {
        while self.read(SR) & SR_TFUL != 0 {}
        self.write_reg(FIFO, byte as u32);
    }

    pub fn write(&mut self, buf: &[u8]) {
        for &b in buf {
            self.send(b);
        }
        // Let the FIFO drain so a following reset or hang doesn't eat output.
        for _ in 0..1_000_000 {
            if self.read(SR) & SR_TEMPTY != 0 {
                break;
            }
        }
    }
}
