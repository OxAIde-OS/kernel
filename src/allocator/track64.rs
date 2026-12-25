//! Call-site live tracker for 64-byte kernel heap allocations (33..=64 B, align <= 64).
//!
//! Uses only fixed static storage (no heap allocation inside the allocator) and tracks
//! live count (`allocs - frees`) per caller stack so transient allocators cancel out
//! and leaking sites stand out in `/scheme/sys/stat` (`heap64_sites` / `heap64_top`).

use core::fmt::Write as _;
use alloc::string::String;
use spin::Mutex;

const MAX_FRAMES: usize = 8;
const MAX_SITES: usize = 512;
const SITE_HASH_CAP: usize = 1024;
const PTR_SLOTS: usize = 32768;
const PTR_MASK: usize = PTR_SLOTS - 1;
const DELTA_MASK: u64 = (1u64 << 40) - 1;

#[derive(Clone, Copy)]
struct Site {
    pcs: [usize; MAX_FRAMES],
    allocs: u64,
    frees: u64,
    live: i64,
}

impl Site {
    const EMPTY: Self = Self {
        pcs: [0; MAX_FRAMES],
        allocs: 0,
        frees: 0,
        live: 0,
    };
}

pub struct SnapshotEntry {
    pub live: i64,
    pub allocs: u64,
    pub pcs: [usize; MAX_FRAMES],
}

impl SnapshotEntry {
    const EMPTY: Self = Self {
        live: 0,
        allocs: 0,
        pcs: [0; MAX_FRAMES],
    };
}

pub struct Snapshot {
    pub sites_used: usize,
    pub tracked_live: i64,
    pub ptr_overflow: u64,
    pub site_overflow: u64,
    pub untracked_free: u64,
    pub top: [SnapshotEntry; 16],
    pub top_len: usize,
}

struct Tracker {
    sites: [Site; MAX_SITES],
    sites_len: usize,
    site_hash: [u16; SITE_HASH_CAP],
    slots: [u64; PTR_SLOTS],
    slots_used: usize,
    tracked_live: i64,
    ptr_overflow: u64,
    site_overflow: u64,
    untracked_free: u64,
}

impl Tracker {
    const fn new() -> Self {
        Self {
            sites: [Site::EMPTY; MAX_SITES],
            sites_len: 0,
            site_hash: [0; SITE_HASH_CAP],
            slots: [0; PTR_SLOTS],
            slots_used: 0,
            tracked_live: 0,
            ptr_overflow: 0,
            site_overflow: 0,
            untracked_free: 0,
        }
    }

    fn site_index(&mut self, pcs: &[usize; MAX_FRAMES]) -> u16 {
        let mask = SITE_HASH_CAP - 1;
        let mut h = hash_pcs(pcs) & mask;
        loop {
            let entry = self.site_hash[h];
            if entry == 0 {
                if self.sites_len + 1 >= MAX_SITES {
                    self.site_overflow += 1;
                    // Reserve the final slot as an aggregated overflow bucket.
                    if self.sites_len < MAX_SITES {
                        self.sites_len = MAX_SITES;
                    }
                    return (MAX_SITES - 1) as u16;
                }
                let idx = self.sites_len;
                self.sites[idx] = Site {
                    pcs: *pcs,
                    allocs: 0,
                    frees: 0,
                    live: 0,
                };
                self.sites_len += 1;
                self.site_hash[h] = (idx + 1) as u16;
                return idx as u16;
            }
            let idx = (entry - 1) as usize;
            if self.sites[idx].pcs == *pcs {
                return idx as u16;
            }
            h = (h + 1) & mask;
        }
    }

    fn insert_ptr(&mut self, ptr: usize, pcs: [usize; MAX_FRAMES]) {
        let Some(delta) = ptr.checked_sub(crate::kernel_heap_offset()) else {
            return;
        };
        let encoded_delta = ((delta as u64) >> 4).wrapping_add(1);
        if encoded_delta == 0 || encoded_delta > DELTA_MASK {
            self.ptr_overflow += 1;
            return;
        }
        if self.slots_used + 1 >= PTR_SLOTS {
            self.ptr_overflow += 1;
            return;
        }
        let site = self.site_index(&pcs);
        let packed = encoded_delta | ((site as u64) << 40);

        let mut i = hash_u64(encoded_delta) & PTR_MASK;
        loop {
            let existing = self.slots[i];
            if existing == 0 {
                self.slots[i] = packed;
                self.slots_used += 1;
                self.sites[site as usize].allocs += 1;
                self.sites[site as usize].live += 1;
                self.tracked_live += 1;
                return;
            }
            if (existing & DELTA_MASK) == encoded_delta {
                // Defensive: replace if somehow already present without double-counting live.
                let old_site = (existing >> 40) as usize;
                if old_site < self.sites_len {
                    self.sites[old_site].live -= 1;
                    self.tracked_live -= 1;
                }
                self.slots[i] = packed;
                self.sites[site as usize].allocs += 1;
                self.sites[site as usize].live += 1;
                self.tracked_live += 1;
                return;
            }
            i = (i + 1) & PTR_MASK;
        }
    }

    fn remove_ptr(&mut self, ptr: usize) {
        let Some(delta) = ptr.checked_sub(crate::kernel_heap_offset()) else {
            self.untracked_free += 1;
            return;
        };
        let encoded_delta = ((delta as u64) >> 4).wrapping_add(1);
        if encoded_delta == 0 || encoded_delta > DELTA_MASK {
            self.untracked_free += 1;
            return;
        }

        let mut i = hash_u64(encoded_delta) & PTR_MASK;
        let found = loop {
            let entry = self.slots[i];
            if entry == 0 {
                self.untracked_free += 1;
                return;
            }
            if (entry & DELTA_MASK) == encoded_delta {
                break i;
            }
            i = (i + 1) & PTR_MASK;
        };

        let site = (self.slots[found] >> 40) as usize;
        self.slots_used -= 1;

        // Backward-shift deletion preserves linear-probing invariants without tombstones.
        let mut empty = found;
        let mut cur = (found + 1) & PTR_MASK;
        loop {
            let entry = self.slots[cur];
            if entry == 0 {
                self.slots[empty] = 0;
                break;
            }
            let ideal = hash_u64(entry & DELTA_MASK) & PTR_MASK;
            if (cur.wrapping_sub(ideal) & PTR_MASK) >= (cur.wrapping_sub(empty) & PTR_MASK) {
                self.slots[empty] = entry;
                empty = cur;
            }
            cur = (cur + 1) & PTR_MASK;
        }

        if site < self.sites_len {
            self.sites[site].frees += 1;
            self.sites[site].live -= 1;
            self.tracked_live -= 1;
        }
    }

    fn snapshot(&self) -> Snapshot {
        let mut top = [SnapshotEntry::EMPTY; 16];
        let mut top_len = 0usize;

        for idx in 0..self.sites_len {
            let s = &self.sites[idx];
            if s.live <= 0 {
                continue;
            }
            let entry = SnapshotEntry {
                live: s.live,
                allocs: s.allocs,
                pcs: s.pcs,
            };
            // Insert sorted descending by (live, allocs).
            let mut pos = top_len;
            while pos > 0
                && (top[pos - 1].live < entry.live
                    || (top[pos - 1].live == entry.live && top[pos - 1].allocs < entry.allocs))
            {
                if pos < top.len() {
                    top[pos] = SnapshotEntry {
                        live: top[pos - 1].live,
                        allocs: top[pos - 1].allocs,
                        pcs: top[pos - 1].pcs,
                    };
                }
                pos -= 1;
            }
            if pos < top.len() {
                top[pos] = entry;
                if top_len < top.len() {
                    top_len += 1;
                }
            }
        }

        Snapshot {
            sites_used: self.sites_len,
            tracked_live: self.tracked_live,
            ptr_overflow: self.ptr_overflow,
            site_overflow: self.site_overflow,
            untracked_free: self.untracked_free,
            top,
            top_len,
        }
    }
}

static TRACKER: Mutex<Tracker> = Mutex::new(Tracker::new());

#[inline]
fn hash_u64(mut x: u64) -> usize {
    x = x.wrapping_mul(0x9e37_79b9_7f4a_7c15);
    (x ^ (x >> 32)) as usize
}

#[inline]
fn hash_pcs(pcs: &[usize; MAX_FRAMES]) -> usize {
    let mut h = 0usize;
    for &pc in pcs {
        h = hash_u64((h as u64) ^ (pc as u64));
    }
    h
}

#[cfg(not(test))]
#[inline]
fn valid_kernel_ptr(addr: usize) -> bool {
    use rmm::Arch;
    addr >= crate::USER_END_OFFSET
        && addr <= usize::MAX - core::mem::size_of::<usize>()
        && addr.is_multiple_of(core::mem::align_of::<usize>())
        && crate::memory::RmmA::virt_is_valid(rmm::VirtualAddress::new(addr))
}

#[cfg(not(test))]
#[inline]
fn valid_text_pc(pc: usize) -> bool {
    pc >= crate::kernel_executable_offsets::__text_start()
        && pc < crate::kernel_executable_offsets::__text_end()
}

#[cfg(not(test))]
#[inline(never)]
unsafe fn capture_pcs() -> [usize; MAX_FRAMES] {
    let mut pcs = [0usize; MAX_FRAMES];
    let mut frame = unsafe { crate::arch::interrupt::trace::StackTrace::start() };
    let mut start_fp = 0usize;
    let mut recorded = 0usize;

    // Frame 0 is capture_pcs -> Allocator::alloc; skip it and capture up to MAX_FRAMES callers.
    for depth in 0..(MAX_FRAMES + 1) {
        let Some(f) = frame else {
            break;
        };
        if !valid_kernel_ptr(f.fp) || !valid_kernel_ptr(f.pc_ptr as usize) {
            break;
        }
        if depth == 0 {
            start_fp = f.fp;
        } else if f.fp <= start_fp || f.fp - start_fp >= 0x10000 {
            break;
        }

        let pc = unsafe { *f.pc_ptr };
        if !valid_text_pc(pc) {
            break;
        }
        if depth >= 1 {
            pcs[recorded] = pc;
            recorded += 1;
            if recorded == MAX_FRAMES {
                break;
            }
        }

        let cur_fp = f.fp;
        let next = unsafe { f.next() };
        if let Some(ref nf) = next
            && (nf.fp <= cur_fp || nf.fp - cur_fp >= 0x8000)
        {
            break;
        }
        frame = next;
    }
    pcs
}

#[cfg(test)]
unsafe fn capture_pcs() -> [usize; MAX_FRAMES] {
    [0; MAX_FRAMES]
}

pub(crate) fn on_alloc(ptr: usize) {
    let pcs = unsafe { capture_pcs() };
    TRACKER.lock().insert_ptr(ptr, pcs);
}

pub(crate) fn on_dealloc(ptr: usize) {
    TRACKER.lock().remove_ptr(ptr);
}

pub(crate) fn write_report(out: &mut String) {
    let snap = TRACKER.lock().snapshot();
    #[cfg(not(test))]
    let koff = crate::kernel_executable_offsets::KERNEL_OFFSET();
    #[cfg(test)]
    let koff = 0usize;

    let _ = writeln!(
        out,
        "heap64_sites: sites={} live={} ptr_ovf={} site_ovf={} untracked={} koff={:#x}",
        snap.sites_used,
        snap.tracked_live,
        snap.ptr_overflow,
        snap.site_overflow,
        snap.untracked_free,
        koff,
    );
    for entry in &snap.top[..snap.top_len] {
        let _ = write!(out, "heap64_top: live={} allocs={} pcs=", entry.live, entry.allocs);
        for (i, &pc) in entry.pcs.iter().enumerate() {
            if pc == 0 {
                break;
            }
            if i > 0 {
                out.push(',');
            }
            let _ = write!(out, "{:#x}", pc);
        }
        out.push('\n');
    }
}
