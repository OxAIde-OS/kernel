//! Bounded exponential backoff for contended spin loops.
//!
//! Cores without the LSE atomics extension (Cortex-A53/A72, ...) implement every read-modify-write as an
//! LDAXR/STLXR loop. Several cores polling one cache line at full speed can keep the owner's release RMW
//! (`RwLock` read/write unlock, `waiting_writers`, TLB flags) failing for a very long time, which showed up as a
//! silent whole-system wedge on the BeagleBone AI-64. Waiting a little longer between polls, with the wait growing
//! while the contention lasts, lets the release go through. Other architectures keep a single `spin_loop` per poll.

pub(crate) struct Backoff {
    #[cfg(target_arch = "aarch64")]
    step: u32,
}

impl Backoff {
    /// Longest wait between two polls, in `spin_loop` hints (ISB on aarch64, tens of cycles each).
    #[cfg(target_arch = "aarch64")]
    const MAX_STEP: u32 = 128;

    #[inline(always)]
    pub(crate) const fn new() -> Self {
        Self {
            #[cfg(target_arch = "aarch64")]
            step: 1,
        }
    }

    /// Wait before the next poll; each call on the same `Backoff` waits twice as long as the previous one, up to
    /// [`Self::MAX_STEP`].
    #[inline(always)]
    pub(crate) fn spin(&mut self) {
        #[cfg(target_arch = "aarch64")]
        {
            for _ in 0..self.step {
                core::hint::spin_loop();
            }
            if self.step < Self::MAX_STEP {
                self.step <<= 1;
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        core::hint::spin_loop();
    }
}
