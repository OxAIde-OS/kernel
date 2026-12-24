//! Tegra Combined UART (TCU): the console of Tegra186/194/234 boards. The
//! debug UART belongs to the SPE (AON) firmware; the CPU talks to it through two
//! HSP shared mailboxes (one per direction), three characters per 32-bit word.
//!
//! Word layout (as used by NVIDIA's BSD-2 edk2-nvidia TegraCombinedSerialPortLib):
//!   bits 23:0  up to three data bytes, first byte in bits 7:0
//!   bits 25:24 number of valid bytes (0..3)
//!   bit  26    flush
//!   bit  27    hardware flush
//!   bit  31    "full": set by the writer, cleared by the reader when consumed
//! The firmware has already set everything up; nothing is initialised here.

use core::ptr;

use crate::{
    scheme::debug::{debug_input, debug_notify},
    sync::CleanLockToken,
};

const FULL: u32 = 1 << 31;
const FLUSH: u32 = 1 << 26;
const COUNT_SHIFT: u32 = 24;

pub struct SerialPort {
    tx: usize,
    rx: usize,
}

impl SerialPort {
    pub const fn new(tx: usize, rx: usize) -> Self {
        Self { tx, rx }
    }

    pub fn rx_base(&self) -> usize {
        self.rx
    }

    pub fn enable_irq(&mut self) {}

    fn send_word(tx: usize, word: u32) {
        // Wait for SPE to consume the previous word (bounded, so a dead SPE can't hang the kernel).
        for _ in 0..1_000_000 {
            if unsafe { ptr::read_volatile(tx as *const u32) } & FULL == 0 {
                break;
            }
        }
        unsafe { ptr::write_volatile(tx as *mut u32, word) };
    }

    pub fn write(&mut self, buf: &[u8]) {
        for chunk in buf.chunks(3) {
            let mut word = FULL | FLUSH | ((chunk.len() as u32) << COUNT_SHIFT);
            for (i, &b) in chunk.iter().enumerate() {
                word |= (b as u32) << (8 * i);
            }
            Self::send_word(self.tx, word);
        }
    }

    /// Lock-free drain of the RX mailbox; returns the number of bytes delivered.
    pub unsafe fn poll_raw(rx: usize, token: &mut CleanLockToken) {
        let mut got = false;
        for _ in 0..64 {
            let word = unsafe { ptr::read_volatile(rx as *const u32) };
            if word & FULL == 0 {
                break;
            }
            let count = ((word >> COUNT_SHIFT) & 3) as usize;
            for i in 0..count {
                let c = (word >> (8 * i)) as u8;
                debug_input(c, token);
                got = true;
            }
            // Mark the mailbox empty (the sender waits for bit 31 to clear).
            unsafe { ptr::write_volatile(rx as *mut u32, 0) };
        }
        if got {
            debug_notify(token);
        }
    }

    pub fn receive(&mut self, token: &mut CleanLockToken) {
        unsafe { Self::poll_raw(self.rx, token) }
    }
}

/// Bring-up aid (remove once the console works): write straight to the Xavier NX TX mailbox through the
/// bootloader's physmap, with no DT and no locks.
pub fn early_puts(s: &str) {
    let tx = crate::PHYS_OFFSET + 0x0c16_8000; // AON HSP shared mailbox 1 (Linux DT: tcu mbox-names "tx")
    for chunk in s.as_bytes().chunks(3) {
        let mut word = FULL | FLUSH | ((chunk.len() as u32) << COUNT_SHIFT);
        for (i, &b) in chunk.iter().enumerate() {
            word |= (b as u32) << (8 * i);
        }
        SerialPort::send_word(tx, word);
    }
}

/// Bring-up probe: read a physical register through the physmap, printing the address first so a fatal
/// bus error (the board resets) still tells us which read it was.
pub fn probe_read(name: &str, phys: usize) {
    early_puts("probe ");
    early_puts(name);
    early_puts("\r\n");
    let v = unsafe { ptr::read_volatile((crate::PHYS_OFFSET + phys) as *const u32) };
    let hex = b"0123456789abcdef";
    let mut buf = [0u8; 12];
    buf[0] = b'=';
    for i in 0..8 {
        buf[1 + i] = hex[((v >> (28 - 4 * i)) & 0xf) as usize];
    }
    buf[9] = b'\r';
    buf[10] = b'\n';
    early_puts(core::str::from_utf8(&buf[..11]).unwrap_or("?"));
}

pub fn probe_hsp(tag: &str) {
    early_puts("== HSP probe ");
    early_puts(tag);
    early_puts("\r\n");
    probe_read("top0 SM0", 0x03c1_0000);
    probe_read("top0 DIMENSIONING", 0x03c0_0380);
    probe_read("top0 DB3 ENABLE", 0x03c9_0304);
}
