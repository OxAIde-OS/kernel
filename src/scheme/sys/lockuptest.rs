use crate::{sync::CleanLockToken, syscall::error::Result};
use alloc::vec::Vec;

/// Test hook for the lockup dump (lockup.rs): reading this file wedges the calling CPU with interrupts off
/// forever. Another CPU must notice the missing timer ticks after ~10 s and dump all CPUs.
pub fn resource(_token: &mut CleanLockToken) -> Result<Vec<u8>> {
    unsafe { crate::arch::interrupt::disable() };
    loop {
        core::hint::spin_loop();
    }
}
