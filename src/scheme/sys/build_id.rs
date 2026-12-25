use crate::{sync::CleanLockToken, syscall::error::Result};
use alloc::vec::Vec;

/// Also embedded as a plain string so the ID can be read from the kernel file with `strings`/`grep -a`.
#[used]
pub static BUILD_ID_MARK: &str = concat!("KBUILDID=", env!("KERNEL_BUILD_ID"));

pub fn resource(_token: &mut CleanLockToken) -> Result<Vec<u8>> {
    Ok(format!("{}\n", env!("KERNEL_BUILD_ID")).into_bytes())
}
