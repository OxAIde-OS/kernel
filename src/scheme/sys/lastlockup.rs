use crate::{sync::CleanLockToken, syscall::error::Result};
use alloc::vec::Vec;

/// The lockup dump the previous run left behind (empty if none), see lockup.rs.
pub fn resource(_token: &mut CleanLockToken) -> Result<Vec<u8>> {
    Ok(crate::lockup::last())
}
