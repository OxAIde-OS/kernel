use alloc::vec::Vec;
use core::fmt::Write;

use crate::{context::contexts, sync::CleanLockToken, syscall::error::Result};

pub fn resource(token: &mut CleanLockToken) -> Result<Vec<u8>> {
    let mut out = crate::sched_trace::dump();
    let mut contexts = contexts(token.downgrade());
    let (contexts, mut token) = contexts.token_split();
    for context_ref in contexts.iter() {
        let c = context_ref.read(token.token());
        let _ = writeln!(
            out,
            "CTX {} pid={} {} status={:?} running={} sched={} queued={} cpu={:?}",
            c.debug_id & 0xFF_FFFF,
            c.pid,
            c.name,
            c.status,
            c.running,
            c.currently_scheduled,
            c.queue_key.is_some(),
            c.cpu_id
        );
    }
    Ok(out.into_bytes())
}
