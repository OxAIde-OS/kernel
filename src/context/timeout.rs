use alloc::collections::VecDeque;

use crate::{
    event,
    scheme::SchemeId,
    sync::{CleanLockToken, LockToken, Mutex, MutexGuard, L0, L1},
    syscall::{
        data::TimeSpec,
        flag::{CLOCK_MONOTONIC, CLOCK_REALTIME, EVENT_READ},
    },
    time,
};

#[derive(Debug)]
struct Timeout {
    pub scheme_id: SchemeId,
    pub event_id: usize,
    pub clock: usize,
    pub time: u128,
    /// CPU that registered the timeout; its timer is programmed for the deadline (aarch64).
    pub owner: usize,
}

type Registry = VecDeque<Timeout>;

static REGISTRY: Mutex<L1, Registry> = Mutex::new(Registry::new());

/// Get the global timeouts list
fn registry(token: LockToken<'_, L0>) -> MutexGuard<'_, L1, Registry> {
    REGISTRY.lock(token)
}

pub fn get_timeout_stat(token: &mut CleanLockToken) -> usize {
    REGISTRY.lock(token.token()).len()
}

pub fn register(
    scheme_id: SchemeId,
    event_id: usize,
    clock: usize,
    time: TimeSpec,
    token: &mut CleanLockToken,
) {
    let owner = crate::cpu_id().get() as usize;
    {
        let mut registry = registry(token.token());
        registry.push_back(Timeout {
            scheme_id,
            event_id,
            clock,
            time: time.to_nanos(),
            owner,
        });
    }
    #[cfg(target_arch = "aarch64")]
    if let Some(mono) = monotonic_deadline(clock, time.to_nanos(), token) {
        crate::arch::device::generic_timer::note_deadline(mono);
    }
}

/// Monotonic-clock nanosecond time at which a timeout on `clock` expires.
#[cfg(target_arch = "aarch64")]
fn monotonic_deadline(clock: usize, time: u128, token: &mut CleanLockToken) -> Option<u128> {
    match clock {
        CLOCK_MONOTONIC => Some(time),
        CLOCK_REALTIME => {
            let start = *time::START.lock(token.token());
            Some(time.saturating_sub(start))
        }
        _ => None,
    }
}

/// Earliest expiry (CNTPCT counts) among the timeouts owned by `cpu`, u64::MAX if none.
#[cfg(target_arch = "aarch64")]
pub fn next_deadline_for(cpu: usize, token: &mut CleanLockToken) -> u64 {
    let start = *time::START.lock(token.token());
    let registry = registry(token.token());
    let mut best = u64::MAX;
    for t in registry.iter().filter(|t| t.owner == cpu) {
        let mono = match t.clock {
            CLOCK_MONOTONIC => t.time,
            CLOCK_REALTIME => t.time.saturating_sub(start),
            _ => continue,
        };
        best = best.min(crate::arch::device::generic_timer::ns_to_counts(mono));
    }
    best
}

pub fn trigger(token: &mut CleanLockToken) {
    let mono = time::monotonic(token);
    let real = time::realtime(token);

    let mut i = 0;
    loop {
        let mut registry = registry(token.token());
        let timeout = if i < registry.len() {
            let trigger = match registry[i].clock {
                CLOCK_MONOTONIC => {
                    let time = registry[i].time;
                    mono >= time
                }
                CLOCK_REALTIME => {
                    let time = registry[i].time;
                    real >= time
                }
                clock => {
                    println!("timeout::trigger: unknown clock {}", clock);
                    true
                }
            };

            if trigger {
                registry.swap_remove_back(i).unwrap()
            } else {
                i += 1;
                continue;
            }
        } else {
            break;
        };
        drop(registry);
        event::trigger(timeout.scheme_id, timeout.event_id, EVENT_READ, token);
    }
}
