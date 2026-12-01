use alloc::vec::Vec;

use crate::{sync::CleanLockToken, syscall::error::Result};

pub fn resource(_token: &mut CleanLockToken) -> Result<Vec<u8>> {
    Ok(crate::irq_trace::dump())
}
