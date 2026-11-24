//! Diagnostic wake-up / direct-switch statistics (cargo feature `wake_stats`).
//!
//! Strictly lock-free: a static table of relaxed atomics indexed by `debug_id & (SLOTS - 1)`. Nothing is stored in
//! `Context` and no context lock is taken or lengthened (collisions between contexts only blur the numbers).
//! The scheduler paths call these with the lock they already hold; they never allocate, log or wait.
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

const SLOTS: usize = 1024;

pub struct Slot {
    wake_stamp: AtomicU64,
    wake_remote: AtomicU64,
    pub wakes: AtomicU64,
    pub wake_ns: AtomicU64,
    pub wake_max_ns: AtomicU64,
    pub slow: AtomicU64,
    pub remote: AtomicU64,
    pub remote_slow: AtomicU64,
    ds_stamp: AtomicU64,
    ds_fallback: AtomicU64,
    pub ds_ok: AtomicU64,
    pub ds_ok_ns: AtomicU64,
    pub ds_fb: AtomicU64,
    pub ds_fb_ns: AtomicU64,
    pub ds_fb_max_ns: AtomicU64,
    /// Handler side: [running elsewhere, scheduled elsewhere, affinity, not runnable, address space busy]
    pub why: [AtomicU64; 5],
    /// Handler side: what the handler was blocked on the last time a direct switch found it not runnable
    /// (pointer and length of the `&'static str` block reason).
    why_reason_ptr: AtomicU64,
    why_reason_len: AtomicU64,
    /// Caller side: debug_id of the handler of its last direct_switch_to, and the CPUs involved in the last fallback.
    pub ds_handler: AtomicU64,
}

impl Slot {
    const fn new() -> Self {
        Self {
            wake_stamp: AtomicU64::new(0),
            wake_remote: AtomicU64::new(0),
            wakes: AtomicU64::new(0),
            wake_ns: AtomicU64::new(0),
            wake_max_ns: AtomicU64::new(0),
            slow: AtomicU64::new(0),
            remote: AtomicU64::new(0),
            remote_slow: AtomicU64::new(0),
            ds_stamp: AtomicU64::new(0),
            ds_fallback: AtomicU64::new(0),
            ds_ok: AtomicU64::new(0),
            ds_ok_ns: AtomicU64::new(0),
            ds_fb: AtomicU64::new(0),
            ds_fb_ns: AtomicU64::new(0),
            ds_fb_max_ns: AtomicU64::new(0),
            why: [const { AtomicU64::new(0) }; 5],
            why_reason_ptr: AtomicU64::new(0),
            why_reason_len: AtomicU64::new(0),
            ds_handler: AtomicU64::new(0),
        }
    }
}

static TABLE: [Slot; SLOTS] = [const { Slot::new() }; SLOTS];
/// direct_switch_to calls where the target was write-locked (no handler known).
pub static DS_LOCKED: AtomicU64 = AtomicU64::new(0);

pub fn slot(id: u32) -> &'static Slot {
    &TABLE[id as usize & (SLOTS - 1)]
}

#[cfg(target_arch = "aarch64")]
fn now_ns() -> u64 {
    let (ticks, freq): (u64, u64);
    unsafe {
        core::arch::asm!("mrs {}, cntpct_el0", out(reg) ticks, options(nomem, nostack));
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq, options(nomem, nostack));
    }
    ((ticks as u128 * 1_000_000_000) / freq.max(1) as u128) as u64
}

#[cfg(not(target_arch = "aarch64"))]
fn now_ns() -> u64 {
    0
}

/// `id` was just made runnable by a wake-up; `remote` = its CPU differs from the waker's.
pub fn wake(id: u32, remote: bool) {
    let s = slot(id);
    s.wake_remote.store(remote as u64, Relaxed);
    s.wake_stamp.store(now_ns().max(1), Relaxed);
}

/// A scheme caller is about to direct-switch (or fall back to the scheduler).
pub fn ds_begin(id: u32, now: u128) {
    let s = slot(id);
    s.ds_fallback.store(0, Relaxed);
    s.ds_stamp.store((now as u64).max(1), Relaxed);
}

pub fn ds_fallback(caller: u32) {
    slot(caller).ds_fallback.store(1, Relaxed);
}

pub fn ds_why(handler: u32, reason: usize, blocked_on: &'static str) {
    let s = slot(handler);
    s.why[reason].fetch_add(1, Relaxed);
    s.why_reason_ptr.store(blocked_on.as_ptr() as u64, Relaxed);
    s.why_reason_len.store(blocked_on.len() as u64, Relaxed);
}

pub fn ds_target(caller: u32, handler: u32) {
    slot(caller).ds_handler.store(handler as u64, Relaxed);
}

impl Slot {
    /// Block reason of the handler at its last failed direct switch ("" if none).
    pub fn last_reason(&self) -> &'static str {
        let (p, l) = (self.why_reason_ptr.load(Relaxed), self.why_reason_len.load(Relaxed));
        if p == 0 || l > 64 {
            return "";
        }
        // SAFETY: stored from a `&'static str` by `ds_why` (ptr and len are written separately, relaxed:
        // a torn pair can only be a mismatched length of another static string, bounded above).
        unsafe { core::str::from_utf8_unchecked(core::slice::from_raw_parts(p as *const u8, l as usize)) }
    }
}

/// `id` starts running at `now` (scheduler time, ns).
pub fn switched_in(id: u32, now: u128) {
    let s = slot(id);
    let now64 = now as u64;
    let ds = s.ds_stamp.swap(0, Relaxed);
    if ds != 0 {
        let lat = now64.saturating_sub(ds);
        if s.ds_fallback.load(Relaxed) != 0 {
            s.ds_fb.fetch_add(1, Relaxed);
            s.ds_fb_ns.fetch_add(lat, Relaxed);
            s.ds_fb_max_ns.fetch_max(lat, Relaxed);
        } else {
            s.ds_ok.fetch_add(1, Relaxed);
            s.ds_ok_ns.fetch_add(lat, Relaxed);
        }
    }
    let w = s.wake_stamp.swap(0, Relaxed);
    if w != 0 {
        let lat = now_ns().saturating_sub(w);
        s.wakes.fetch_add(1, Relaxed);
        s.wake_ns.fetch_add(lat, Relaxed);
        s.wake_max_ns.fetch_max(lat, Relaxed);
        let slow = (lat > 1_000_000) as u64;
        s.slow.fetch_add(slow, Relaxed);
        if s.wake_remote.load(Relaxed) != 0 {
            s.remote.fetch_add(1, Relaxed);
            s.remote_slow.fetch_add(slow, Relaxed);
        }
    }
}
