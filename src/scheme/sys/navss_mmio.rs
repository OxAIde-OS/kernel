//! `/scheme/sys/navss_mmio`: root-only batched 32-bit MMIO on the K3 (J721E) MCU NAVSS data-path windows.
//!
//! Why this exists: the NAVSS ring accelerator run-time pages, the ring FIFO and proxy windows and the UDMAP
//! channel run-time pages reject accesses that reach the interconnect as unprivileged (an EL0 load or store
//! ends in an asynchronous SError, while the same access from EL1 works; no firewall entry is involved). The
//! drivers run at EL0, so they hand a batch of register accesses to the kernel, which performs them at EL1.
//!
//! Interface: open `/scheme/sys/navss_mmio` (root only), then `SYS_CALL` with `CallFlags::READ | WRITE`
//! and a payload of 16-byte entries `{ op: u32, value: u32, addr: u64 }` (native endian), `op` 0 = read,
//! 1 = write. Every entry is validated first (aligned 32-bit access inside a whitelisted window); nothing is
//! executed if one is invalid (EINVAL). The batch then runs in order between `dsb sy` barriers and read
//! values are stored back into the `value` fields. Returns the number of entries. At most 256 entries.
//!
//! The windows are the J721E MCU NAVSS ones (plus the main UDMASS interrupt aggregator), enabled only when the device tree has the MCU UDMAP node.

use crate::{
    dtb::global_dtb,
    memory::{map_device_memory, PhysicalAddress, RmmA, RmmArch, PAGE_SIZE},
    sync::CleanLockToken,
    syscall::{
        error::{Error, Result, EINVAL},
        usercopy::UserSliceRw,
    },
};
use alloc::{collections::BTreeSet, vec::Vec};
use core::sync::atomic::{AtomicU8, Ordering};

/// (base, size): ringacc RT, ringacc FIFOs, ringacc proxy target, UDMAP tchan RT, UDMAP rchan RT, and the
/// virtual-interrupt status registers of the main UDMASS interrupt aggregator (the MCU rings raise their
/// completion events there; 0x1000 per vint: enable, status, masked status).
const WINDOWS: [(usize, usize); 6] = [
    (0x33d0_0000, 0x10_0000),
    (0x2b80_0000, 0x40_0000),
    (0x2b00_0000, 0x40_0000),
    (0x2a50_0000, 0x4_0000),
    (0x2aa0_0000, 0x4_0000),
    (0x2a80_0000, 0x4_0000),
];
const ENTRY: usize = 16;
const MAX_ENTRIES: usize = 256;

/// 0 = not checked, 1 = enabled, 2 = not a J721E device tree.
static ENABLED: AtomicU8 = AtomicU8::new(0);
static MAPPED: spin::Mutex<BTreeSet<usize>> = spin::Mutex::new(BTreeSet::new());

fn enabled() -> bool {
    match ENABLED.load(Ordering::Relaxed) {
        0 => {
            let on = global_dtb()
                .and_then(|r| r.ok())
                .is_some_and(|fdt| fdt.all_compatible(&["ti,j721e-navss-mcu-udmap"]).next().is_some());
            ENABLED.store(if on { 1 } else { 2 }, Ordering::Relaxed);
            on
        }
        v => v == 1,
    }
}

fn allowed(addr: usize) -> bool {
    addr & 3 == 0 && WINDOWS.iter().any(|&(base, size)| addr >= base && addr - base < size)
}

pub fn call(payload: UserSliceRw) -> Result<usize> {
    if !enabled() {
        return Err(Error::new(crate::syscall::error::ENODEV));
    }
    let len = payload.len();
    if len == 0 || len % ENTRY != 0 || len / ENTRY > MAX_ENTRIES {
        return Err(Error::new(EINVAL));
    }
    let mut buf: Vec<u8> = alloc::vec![0; len];
    payload.copy_to_slice(&mut buf)?;

    // Validate everything and map the pages before touching any register.
    for e in buf.chunks_exact(ENTRY) {
        let op = u32::from_ne_bytes(e[0..4].try_into().unwrap());
        let addr = u64::from_ne_bytes(e[8..16].try_into().unwrap()) as usize;
        if op > 1 || !allowed(addr) {
            return Err(Error::new(EINVAL));
        }
        let page = addr & !(PAGE_SIZE - 1);
        let mut mapped = MAPPED.lock();
        if mapped.insert(page) {
            unsafe { map_device_memory(PhysicalAddress::new(page), PAGE_SIZE) };
        }
    }

    unsafe { core::arch::asm!("dsb sy", options(nostack)) };
    for e in buf.chunks_exact_mut(ENTRY) {
        let op = u32::from_ne_bytes(e[0..4].try_into().unwrap());
        let value = u32::from_ne_bytes(e[4..8].try_into().unwrap());
        let addr = u64::from_ne_bytes(e[8..16].try_into().unwrap()) as usize;
        let virt = RmmA::phys_to_virt(PhysicalAddress::new(addr)).data() as *mut u32;
        if op == 0 {
            let v = unsafe { core::ptr::read_volatile(virt) };
            e[4..8].copy_from_slice(&v.to_ne_bytes());
        } else {
            unsafe { core::ptr::write_volatile(virt, value) };
        }
    }
    unsafe { core::arch::asm!("dsb sy", "isb", options(nostack)) };
    payload.copy_from_slice(&buf)?;
    Ok(len / ENTRY)
}
