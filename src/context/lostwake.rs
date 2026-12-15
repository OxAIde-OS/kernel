//! Lost-wake-up detector (old-tracker#36), run from the BSP timer tick about every 0.5 s.
//!
//! 1. A soft-blocked context whose timeout (`wake`) expired more than 1 s ago was never woken by the
//!    timer path: log it, then wake it exactly like the timer would (rescue, so the machine stays usable).
//! 2. A user context that has existed 8 s without ever running (zero CPU time): log a dump of every context (once per stuck context), to find which side lost the wake.
use alloc::{sync::Arc, vec::Vec};
use core::sync::atomic::{AtomicU64, Ordering};
use spin::Mutex;

use crate::{
    context::{self, ContextLock, Status},
    sync::CleanLockToken,
};

static LAST: AtomicU64 = AtomicU64::new(0);
static ARMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
// (context ptr, cpu time at first sight, first seen ns, already dumped)
static SEEN: Mutex<Vec<(usize, u128, u128, bool)>> = Mutex::new(Vec::new());


pub fn tick(token: &mut CleanLockToken) {
    // Any CPU may run the sweep (a dead BSP tick must not disable it); one at a time, every 0.5 s.
    let now = crate::time::monotonic(token);
    let last = LAST.load(Ordering::Relaxed);
    let now64 = now as u64;
    if now64 < last.saturating_add(500_000_000)
        || LAST.compare_exchange(last, now64, Ordering::Relaxed, Ordering::Relaxed).is_err()
    {
        return;
    }
    if !ARMED.swap(true, Ordering::Relaxed) {
        println!("LOSTWAKE detector armed (first sweep on cpu {})", crate::cpu_id().get());
    }

    for (c, phys, expected, found) in crate::syscall::futex::sweep_changed_words(now, token) {
        println!(
            "LOSTWAKE futex: phys {:#x} waiter expects {} but the word is {} (waiting >2 s); waking it",
            phys, expected, found
        );
        context::unblock_context(&c, &mut token.downgrade());
    }

    let mut late: Vec<(Arc<ContextLock>, u128)> = Vec::new();
    let mut calls: Vec<(Arc<ContextLock>, u128)> = Vec::new();
    {
        let Some(mut guard) = context::CONTEXTS.try_read(token.token()) else {
            return;
        };
        let (list, mut lt) = guard.token_split();
        for c in list.iter() {
            let Some(g) = c.try_read(lt.token()) else {
                continue;
            };
            // A user context that has never run at all (not even its first instruction), seen again 8 s
            // later: "forked context never started" (old-tracker#36).
            if g.userspace && g.active_cpu_time == 0 && g.sched_cpu_time == 0
                && !matches!(g.status, Status::Dead { .. })
            {
                calls.push((c.0.clone(), 0));
                continue;
            }
            if !matches!(g.status, Status::Blocked) {
                continue;
            }
            if let Some(w) = g.wake
                && now > w + 1_000_000_000
            {
                late.push((c.0.clone(), w));
            }
        }
    }

    for (c, w) in late {
        let Some(mut g) = c.try_write(token.token()) else {
            continue;
        };
        if g.status.is_soft_blocked() && g.wake == Some(w) {
            println!(
                "LOSTWAKE timer: pid {} '{}' reason '{}' wake {} now {} (late {} ms) cpu {:?} running {} sched {} q {} last_unblock {:?}",
                g.pid,
                g.name.as_str(),
                g.status_reason,
                w,
                now,
                (now - w) / 1_000_000,
                g.cpu_id,
                g.running,
                g.currently_scheduled,
                g.queue_key.is_some(),
                g.last_unblock
            );
            g.wake = None;
            g.unblock_no_ipi();
            let cpu = g.cpu_id;
            drop(g);
            context::wakeup_context(&c, cpu, &mut token.downgrade());
        }
    }

    let mut dump = false;
    {
        let mut seen = SEEN.lock();
        seen.retain(|(p, ..)| calls.iter().any(|(c, _)| Arc::as_ptr(c) as usize == *p));
        for (c, cpu_time) in &calls {
            let p = Arc::as_ptr(c) as usize;
            match seen.iter_mut().find(|e| e.0 == p) {
                Some(e) if e.1 != *cpu_time => {
                    e.1 = *cpu_time;
                    e.2 = now;
                    e.3 = false;
                }
                Some(e) => {
                    if !e.3 && now > e.2 + 8_000_000_000 {
                        e.3 = true;
                        dump = true;
                    }
                }
                None => {
                    if seen.len() < 64 {
                        seen.push((p, *cpu_time, now, false));
                    }
                }
            }
        }
    }
    if dump {
        println!("LOSTWAKE call: a user context has not run once for 8 s after creation; context table:");
        if let Some(mut guard) = context::CONTEXTS.try_read(token.token()) {
            let (list, mut lt) = guard.token_split();
            for c in list.iter() {
                if let Some(g) = c.try_read(lt.token()) {
                    println!(
                        "  pid {} '{}' {:?} reason '{}' wake {:?} cpu {:?} run {} sched {} q {} user {} unblocked_at {:?}",
                        g.pid,
                        g.name.as_str(),
                        g.status,
                        g.status_reason,
                        g.wake,
                        g.cpu_id,
                        g.running,
                        g.currently_scheduled,
                        g.queue_key.is_some(),
                        g.userspace,
                        g.last_unblock
                    );
                }
            }
        }
    }
}
