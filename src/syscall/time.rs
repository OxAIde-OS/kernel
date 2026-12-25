use crate::{
    context,
    sync::CleanLockToken,
    syscall::{
        data::TimeSpec,
        error::*,
        flag::{CLOCK_MONOTONIC, CLOCK_REALTIME},
    },
    time,
};

use super::usercopy::{UserSliceRo, UserSliceWo};

pub fn clock_gettime(clock: usize, buf: UserSliceWo, token: &mut CleanLockToken) -> Result<()> {
    let arch_time = match clock {
        CLOCK_REALTIME => time::realtime(token),
        CLOCK_MONOTONIC => time::monotonic(token),
        _ => return Err(Error::new(EINVAL)),
    };

    buf.copy_exactly(&TimeSpec::from_nanos(arch_time))
}

/// Nanosleep will sleep by switching the current context
/// Sleeps/timeouts that had to block again because the context was woken before its deadline without a signal
/// (OxAIde-OS/kernel#18; the clock fix should make this stay 0).
pub static EARLY_REBLOCKS: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

pub fn note_early_reblock(what: &str, now: u128, deadline: u128) {
    let n = EARLY_REBLOCKS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    if n < 16 || n % 256 == 0 {
        warn!("early wake #{n}: {what} {} ns before its deadline, blocking again", deadline.saturating_sub(now));
    }
}

pub fn nanosleep(
    req_buf: UserSliceRo,
    rem_buf_opt: Option<UserSliceWo>,
    token: &mut CleanLockToken,
) -> Result<()> {
    let req = unsafe { req_buf.read_exact::<TimeSpec>()? };

    if req.tv_sec < 0 || req.tv_nsec < 0 || req.tv_nsec >= time::NANOS_PER_SEC as i32 {
        return Err(Error::new(EINVAL));
    }

    let start = time::monotonic(token);
    let end = start + req.to_nanos();

    // Sleep until `end`. A wakeup before the deadline that no signal explains (any `unblock` of the context:
    // OxAIde-OS/kernel#18) must not end the sleep: block again for the remainder.
    let was_interrupted = loop {
        {
            let context_lock = context::current();
            let context = context_lock.upgradeable_read(token.token());

            if let Some((tctl, pctl, _)) = context.sigcontrol()
                && tctl.currently_pending_unblocked(pctl) != 0
            {
                return Err(Error::new(EINTR));
            }
            let mut context = context.upgrade();
            context.wake = Some(end);
            context.block("nanosleep");
        }

        context::switch(token);

        // The scheduler clears `wake` when the deadline passed.
        let early = context::current()
            .write(token.token())
            .wake
            .take()
            .is_some();
        if !early {
            break false;
        }
        if time::monotonic(token) >= end {
            break false;
        }
        let signalled = {
            let context_lock = context::current();
            let context = context_lock.read(token.token());
            context
                .sigcontrol()
                .is_some_and(|(tctl, pctl, _)| tctl.currently_pending_unblocked(pctl) != 0)
        };
        if signalled {
            break true;
        }
        note_early_reblock("nanosleep", time::monotonic(token), end);
        // spurious wake: sleep the rest
    };

    if let Some(rem_buf) = rem_buf_opt {
        let current = time::monotonic(token);

        rem_buf.copy_exactly(&if current < end {
            let diff = end - current;
            TimeSpec::from_nanos(diff)
        } else {
            TimeSpec::default()
        })?;
    }

    if was_interrupted {
        Err(Error::new(EINTR))
    } else {
        Ok(())
    }
}

pub fn sched_yield(token: &mut CleanLockToken) -> Result<()> {
    context::switch(token);
    // TODO: Do this check in userspace
    context::signal::signal_handler(token);
    Ok(())
}
