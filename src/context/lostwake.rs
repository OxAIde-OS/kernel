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
static TSEEN: Mutex<Vec<(usize, u128, u128, u32)>> = Mutex::new(Vec::new());
static TCOWD_LAST_DUMP: AtomicU64 = AtomicU64::new(0);
static HEARTBEAT: AtomicU64 = AtomicU64::new(0);
static TCW_LAST: AtomicU64 = AtomicU64::new(0);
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
    let mut tcowd: Vec<Arc<ContextLock>> = Vec::new();
    let mut tcowd_sum: u128 = 0;
    // true if any tcowd context made progress within the last 5 s (idle workers must not trigger the dump)
    let mut tcowd_fresh = false;
    // Unconditional compact per-context line for tcowd every 5 s (old-tracker#36): no trigger needed.
    let want_tcw = now > TCW_LAST.load(Ordering::Relaxed) as u128 + 5_000_000_000;
    if want_tcw {
        TCW_LAST.store(now as u64, Ordering::Relaxed);
    }
    {
        let Some(mut guard) = context::CONTEXTS.try_read(token.token()) else {
            return;
        };
        let (list, mut lt) = guard.token_split();
        for c in list.iter() {
            let Some(g) = c.try_read(lt.token()) else {
                continue;
            };
            if g.name.as_str().contains("tcowd") {
                tcowd.push(c.0.clone());
                // Any tcowd context that used to make progress regularly (3+ CPU-time changes seen) and has
                // not for 5 s: blocked on a futex / scheme call / network, or spinning (time changes then).
                let p = Arc::as_ptr(&c.0) as usize;
                let t = g.active_cpu_time + g.sched_cpu_time;
                let mut seen = TSEEN.lock();
                if want_tcw {
                    let prev = seen.iter().find(|e| e.0 == p).map(|e| e.1).unwrap_or(t);
                    let sys = g
                        .current_syscall()
                        .map(|[a, b, c2, d, e, f, g2]| crate::syscall::debug::format_call(a, b, c2, d, e, f, g2))
                        .unwrap_or_default();
                    let rip = g.regs().map(|r| r.instr_pointer()).unwrap_or(0);
                    println!(
                        "LOSTWAKE tcw: ctx {:x} {:?} '{}' sys [{}] dt {} us cpu {:?} run {} rip {:#x} wake {:?}",
                        p & 0xffffff,
                        g.status,
                        g.status_reason,
                        sys,
                        (t - prev) / 1000,
                        g.cpu_id,
                        g.running,
                        rip,
                        g.wake.map(|w| (w as i128 - now as i128) / 1_000_000)
                    );
                }
                match seen.iter_mut().find(|e| e.0 == p) {
                    Some(e) if e.1 != t => {
                        e.1 = t;
                        e.2 = now;
                        e.3 += 1;
                        tcowd_fresh = true;
                    }
                    Some(e) => {
                        if e.3 >= 3 && now > e.2 + 5_000_000_000 {
                            tcowd_sum = 1; // stuck: triggers the dump below
                        } else if now <= e.2 + 5_000_000_000 {
                            tcowd_fresh = true;
                        }
                    }
                    None => seen.push((p, t, now, 0)),
                }
            }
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

    if want_tcw {
        for c in &tcowd {
            let blocked_futex = c.try_read(token.token()).is_some_and(|g| g.status_reason == "futex" && g.status.is_soft_blocked());
            if blocked_futex {
                println!(
                    "LOSTWAKE tcw-futex: ctx {:x} is blocked in futex; registered in the futex table: {:?}",
                    Arc::as_ptr(c) as usize & 0xffffff,
                    crate::syscall::futex::is_registered(c, token)
                );
            }
        }
    }

    // tcowd's main thread must run at least once a second: if none of its contexts used CPU for 5 s, dump
    // everything the scheduler knows about them (old-tracker#36).
    if tcowd_sum == 1 && !tcowd_fresh && now > TCOWD_LAST_DUMP.load(Ordering::Relaxed) as u128 + 20_000_000_000 {
        TCOWD_LAST_DUMP.store(now as u64, Ordering::Relaxed);
        dump_tcowd(now, &tcowd, token);
    }
    if now > HEARTBEAT.load(Ordering::Relaxed) as u128 + 30_000_000_000 {
        HEARTBEAT.store(now as u64, Ordering::Relaxed);
        println!("LOSTWAKE heartbeat: detector alive on cpu {}, {} tcowd contexts", crate::cpu_id().get(), tcowd.len());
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
        crate::scheme::user::debug_dump(token);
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

fn dump_tcowd(now: u128, tcowd: &[Arc<ContextLock>], token: &mut CleanLockToken) {
    crate::scheme::user::debug_dump(token);
    crate::event::debug_dump(token);
    println!("LOSTWAKE tcowd: a tcowd context that ran regularly has not run for 5 s (now {now})");
    for c in tcowd {
        if let Some(g) = c.try_read(token.token()) {
            println!(
                "  tcowd pid {} {:?} reason '{}' wake {:?} (in {} ms) cpu {:?} run {} sched {} queued {} user {} aff {:?} last_unblock {:?} times {} {}",
                g.pid,
                g.status,
                g.status_reason,
                g.wake,
                g.wake.map(|w| (w as i128 - now as i128) / 1_000_000).unwrap_or(0),
                g.cpu_id,
                g.running,
                g.currently_scheduled,
                g.queue_key.is_some(),
                g.userspace,
                g.sched_affinity,
                g.last_unblock,
                g.active_cpu_time,
                g.sched_cpu_time
            );
            if let Some([a, b, c2, d, e, f, g2]) = g.current_syscall() {
                println!("    in syscall: {}", crate::syscall::debug::format_call(a, b, c2, d, e, f, g2));
            }
        } else {
            println!("  tcowd context locked");
        }
    }
    for p in crate::percpu::all_percpu_blocks() {
        let si = &p.switch_internals;
        let Some(rq) = si.run_queue.try_lock() else {
            println!("  cpu {:?}: run queue locked", p.cpu_id);
            continue;
        };
        println!(
            "  cpu {:?}: queue {} (len atomic {}) timers {} v {} stealable {}",
            p.cpu_id,
            rq.queue.len(),
            si.queue_len.load(Ordering::Relaxed),
            rq.timers.len(),
            rq.v,
            si.stealable.load(Ordering::Relaxed)
        );
        for (k, v) in rq.queue.iter().take(8) {
            let name = v
                .context_ref
                .upgrade()
                .and_then(|c| c.try_read(token.token()).map(|g| (g.pid, g.name.as_str().chars().take(40).collect::<alloc::string::String>())));
            println!("    queued vd {} {:?}", k.vd, name);
        }
        for (w, c) in rq.timers.iter().take(8) {
            let name = c
                .upgrade()
                .and_then(|c| c.try_read(token.token()).map(|g| (g.pid, g.name.as_str().chars().take(40).collect::<alloc::string::String>())));
            println!("    timer in {} ms {:?}", (*w as i128 - now as i128) / 1_000_000, name);
        }
    }
}
