use alloc::{string::String, vec::Vec};
use core::fmt::Write;
use core::sync::atomic::Ordering::Relaxed;

use crate::{
    context::{contexts, wake_stats},
    sync::CleanLockToken,
    syscall::error::Result,
};

/// Per-context wake-up latency and direct_switch_to statistics (feature `wake_stats`). Contexts are matched to the
/// lock-free counter table by `debug_id & 1023` (collisions possible); only the context list is read-locked, as
/// `sys:context` does.
pub fn resource(token: &mut CleanLockToken) -> Result<Vec<u8>> {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{:<6}{:<5}{:<9}{:<9}{:<10}{:<7}{:<8}{:<7}{:<9}{:<10}{:<8}{:<10}{:<10}{:<18}{:<7}{:<12}{}",
        "PID", "CPU", "WAKES", "AVG_US", "MAX_US", "SLOW", "REMOTE", "RSLOW", "DS_OK", "DS_OK_US", "DS_FB", "DS_FB_US", "DS_FBMAX", "WHY run/sch/aff/blk/as", "ID", "LASTHANDLER", "HANDLER_BLOCKED_ON / NAME"
    );
    let mut rows = Vec::new();
    {
        let mut contexts = contexts(token.downgrade());
        let (contexts, mut token) = contexts.token_split();
        for context_ref in contexts.iter() {
            let c = context_ref.read(token.token());
            rows.push((c.pid, c.cpu_id.map_or(-1i64, |c| c.get() as i64), c.debug_id, c.name));
        }
    }
    rows.sort_by_key(|r| r.0);
    for (pid, cpu, id, name) in rows {
        let s = wake_stats::slot(id);
        let wakes = s.wakes.load(Relaxed);
        let ok = s.ds_ok.load(Relaxed);
        let fb = s.ds_fb.load(Relaxed);
        let _ = writeln!(
            out,
            "{:<6}{:<5}{:<9}{:<9}{:<10}{:<7}{:<8}{:<7}{:<9}{:<10}{:<8}{:<10}{:<10}{:<18}{:<7}{:<12}{}",
            pid,
            cpu,
            wakes,
            if wakes > 0 { s.wake_ns.load(Relaxed) / wakes / 1000 } else { 0 },
            s.wake_max_ns.load(Relaxed) / 1000,
            s.slow.load(Relaxed),
            s.remote.load(Relaxed),
            s.remote_slow.load(Relaxed),
            ok,
            if ok > 0 { s.ds_ok_ns.load(Relaxed) / ok / 1000 } else { 0 },
            fb,
            if fb > 0 { s.ds_fb_ns.load(Relaxed) / fb / 1000 } else { 0 },
            s.ds_fb_max_ns.load(Relaxed) / 1000,
            format!(
                "{}/{}/{}/{}/{}",
                s.why[0].load(Relaxed),
                s.why[1].load(Relaxed),
                s.why[2].load(Relaxed),
                s.why[3].load(Relaxed),
                s.why[4].load(Relaxed)
            ),
            id,
            s.ds_handler.load(Relaxed),
            format!("{:<16}{}", s.last_reason(), name)
        );
    }
    let _ = writeln!(
        out,
        "direct_switch_to: target write-locked (fallback, handler unknown) {}",
        wake_stats::DS_LOCKED.load(Relaxed)
    );
    Ok(out.into_bytes())
}
