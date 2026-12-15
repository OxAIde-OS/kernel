use alloc::{string::String, vec::Vec};
use core::fmt::Write;
use core::sync::atomic::Ordering::Relaxed;

use crate::{
    context::{contexts, wake_diag},
    cpu_set::LogicalCpuId,
    percpu::get_percpu_block,
    sync::CleanLockToken,
    syscall::error::Result,
};

/// Who failed to wake whom (feature `wake_diag`): per-CPU timer queues and wake accounting, then every blocked
/// context with its last block / unblock / timeout record, then every userspace scheme's request state.
pub fn resource(token: &mut CleanLockToken) -> Result<Vec<u8>> {
    let mut out = String::new();
    let now = wake_diag::now_ns();
    let _ = writeln!(out, "WAKEDIAG now_ns={}", now);

    // Timer queues: (deadline, context debug id) per CPU, to tell a lost timer from a timer that never fires.
    let mut queued: Vec<(u32, usize, u128)> = Vec::new();
    for i in 0..crate::cpu_count() {
        let Some(p) = get_percpu_block(LogicalCpuId::new(i)) else { continue };
        let u = i as usize;
        let (scans, fired, requeued) = if u < wake_diag::MAX_CPUS {
            (wake_diag::SCANS[u].load(Relaxed), wake_diag::FIRED[u].load(Relaxed), wake_diag::REQUEUED[u].load(Relaxed))
        } else {
            (0, 0, 0)
        };
        let _ = write!(
            out,
            "CPU {} idle={} scans={} timeouts_fired={} timers_requeued={} queue_len={} last_tick={} diag_wake={:?}",
            i,
            crate::context::switch::IDLE_CPUS[u].load(Relaxed),
            scans,
            fired,
            requeued,
            p.switch_internals.queue_len.load(Relaxed),
            p.last_tick.load(Relaxed),
            [0, 1, 2, 3, 4, 5].map(|k| p.diag_wake[k].load(Relaxed)),
        );
        match p.switch_internals.run_queue.try_lock() {
            Some(rq) => {
                let timers = rq.diag_timers();
                drop(rq);
                let first = timers.first().map(|t| t.0);
                let _ = writeln!(
                    out,
                    " timers={} first_deadline_in_ms={:?}",
                    timers.len(),
                    first.map(|d| (d as i128 - now as i128) / 1_000_000)
                );
                for (d, w) in timers {
                    if let Some(c) = w.upgrade() {
                        if let Some(g) = c.try_read(token.token()) {
                            queued.push((g.debug_id, u, d));
                        }
                    }
                }
            }
            None => {
                let _ = writeln!(out, " run_queue LOCKED");
            }
        }
    }

    let mut rows = Vec::new();
    {
        let mut contexts = contexts(token.downgrade());
        let (contexts, mut token) = contexts.token_split();
        for context_ref in contexts.iter() {
            let Some(c) = context_ref.try_read(token.token()) else {
                let _ = writeln!(out, "CTX <locked>");
                continue;
            };
            if c.status.is_runnable() {
                continue;
            }
            rows.push((
                c.pid,
                c.debug_id,
                c.name,
                c.status.clone(),
                c.status_reason,
                c.wake,
                c.cpu_id,
                c.last_unblock,
                c.addr_space().ok().cloned(),
            ));
        }
    }
    rows.sort_by_key(|r| r.0);
    for (pid, id, name, status, reason, wake, cpu, last_unblock, asp) in rows {
        let hard = !status.is_soft_blocked();
        let _ = write!(out, "CTX {} pid={} {} {}{} cpu={:?}", id, pid, name, if hard { "HARD " } else { "" }, reason, cpu.map(|c| c.get()));
        if let Some(w) = wake {
            let t = queued.iter().find(|q| q.0 == id && q.2 == w);
            let _ = write!(
                out,
                " timeout_in_ms={} in_timer_queue={}",
                (w as i128 - now as i128) / 1_000_000,
                match t {
                    Some(t) => alloc::format!("cpu{}", t.1),
                    None => alloc::string::String::from("NO"),
                }
            );
        }
        if let Some(l) = last_unblock {
            let _ = write!(out, " ctx.last_unblock={}:{}", l.file(), l.line());
        }
        if let Some(s) = wake_diag::slot_of(id) {
            let ago = |t: u64| if t == 0 { -1 } else { (now.saturating_sub(t) / 1_000_000) as i64 };
            let arg = s.blk_arg.load(Relaxed);
            let _ = write!(
                out,
                " | blocked {}ms ago on '{}' arg={}:{:#x} armed_deadline={}",
                ago(s.blk_t.load(Relaxed)),
                wake_diag::reason_str(s.blk_reason.load(Relaxed)),
                arg >> 56,
                arg & 0x00FF_FFFF_FFFF_FFFF,
                s.blk_wake.load(Relaxed),
            );
            let info = s.wk_info.load(Relaxed);
            let (file, line) = wake_diag::loc_str(s.wk_loc.load(Relaxed));
            let _ = write!(
                out,
                " | last_unblock_call {}ms ago cpu={} changed={} at {}:{} n={} nochange={}",
                ago(s.wk_t.load(Relaxed)),
                info >> 56,
                (info >> 48) & 1,
                file,
                line,
                s.wk_n.load(Relaxed),
                s.wk_nochange.load(Relaxed),
            );
            if arg >> 56 == 2 {
                let va = s.blk_va.load(Relaxed);
                let now_phys = asp.as_ref().and_then(|a| {
                    a.acquire_read(token.downgrade())
                        .table
                        .utable
                        .translate(crate::memory::VirtualAddress::new(va as usize))
                        .map(|(p, _)| p.data() & !0xfff)
                });
                let _ = write!(
                    out,
                    " | futex va={:#x} phys_now={} {}",
                    va,
                    match now_phys {
                        Some(p) => alloc::format!("{:#x}", p),
                        None => alloc::string::String::from("unmapped"),
                    },
                    if now_phys == Some((arg & 0x00FF_FFFF_FFFF_F000) as usize) { "same" } else { "REMAPPED" }
                );
            }
            let _ = write!(out, " | timeout fired {}ms ago n={}", ago(s.tmo_t.load(Relaxed)), s.tmo_n.load(Relaxed));
        }
        let _ = writeln!(out);
    }

    for inner in crate::scheme::diag_user_inners(token) {
        inner.diag_dump(&mut out, token);
    }
    Ok(out.into_bytes())
}
