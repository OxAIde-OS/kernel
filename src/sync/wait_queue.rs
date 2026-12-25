use alloc::collections::VecDeque;
use syscall::{EAGAIN, EINTR};

use crate::{
    sync::{CleanLockToken, LockToken, Mutex, WaitCondition, L1, L2},
    syscall::{
        error::{Error, Result, EINVAL},
        usercopy::UserSliceWo,
    },
};

/// Most items one `receive_into_user` moves out of the queue per call.
const MAX_RECEIVE_BATCH: usize = 16;

#[derive(Debug)]
pub struct WaitQueue<T> {
    inner: Mutex<L2, VecDeque<T>>,
    pub condition: WaitCondition,
}

impl<T> WaitQueue<T> {
    pub const fn new() -> WaitQueue<T> {
        WaitQueue {
            inner: Mutex::new(VecDeque::new()),
            condition: WaitCondition::new(),
        }
    }
    pub fn debug_len(&self, token: &mut CleanLockToken) -> Option<usize> {
        self.inner.try_lock(token.token()).map(|g| g.len())
    }
    pub fn debug_waiters(&self, token: &mut CleanLockToken) -> Option<usize> {
        self.condition.debug_waiters(token)
    }
    /// Drop queued items for which `keep` returns false.
    pub fn retain(&self, keep: impl FnMut(&T) -> bool, token: &mut CleanLockToken) -> usize {
        let mut inner = self.inner.lock(token.token());
        let before = inner.len();
        inner.retain(keep);
        before - inner.len()
    }
    pub fn is_currently_empty(&self, token: &mut CleanLockToken) -> bool {
        self.inner.lock(token.token()).is_empty()
    }
    pub fn receive_into_user(
        &self,
        buf: UserSliceWo,
        block: bool,
        reason: &'static str,
        token: &mut CleanLockToken,
    ) -> Result<usize> {
        let cap = core::cmp::min(buf.len() / size_of::<T>(), MAX_RECEIVE_BATCH);
        let mut items: arrayvec::ArrayVec<T, MAX_RECEIVE_BATCH> = arrayvec::ArrayVec::new();
        loop {
            let inner = self.inner.lock(token.token());
            let (mut inner, mut token) = inner.into_split();

            if inner.is_empty() {
                if block {
                    // SAFETY: Uses wait_inner because this inner is L2. It's guaranteed there's no other
                    // lock held at this point because clean token is provided from caller.
                    if !self.condition.wait_inner(inner, reason, &mut token) {
                        // Interrupted: handled after the loop, where the
                        // caller's lock token is available again.
                        break;
                    }
                    continue;
                } else if buf.is_empty() {
                    return Ok(0);
                } else if buf.len() < size_of::<T>() {
                    return Err(Error::new(EINVAL));
                } else {
                    // TODO: EWOULDBLOCK?
                    return Err(Error::new(EAGAIN));
                }
            }

            // Never copy to user memory under the queue lock (old-tracker#32, #28): the copy can page-fault, and
            // the fault handler then needs the address-space lock, while every sender spins on this lock. Move
            // the items out first, drop the lock, copy, and put the items back if the copy fails.
            let n = core::cmp::min(inner.len(), cap);
            if n == 0 {
                return Ok(0);
            }
            items.extend(inner.drain(..n));
            drop(inner);
            drop(token);

            // Keep filling the caller's buffer, one small chunk at a time, until the queue is empty or the buffer
            // is full: a daemon reads once per wake-up and relies on getting everything that is pending, and send()
            // wakes only one receiver per item.
            let mut total = 0usize;
            let mut dst = buf;
            loop {
                let bytes = unsafe {
                    core::slice::from_raw_parts(
                        items.as_ptr().cast::<u8>(),
                        items.len() * size_of::<T>(),
                    )
                };
                match dst.copy_common_bytes_from_slice(bytes) {
                    Ok(copied) => {
                        total += copied;
                        items.clear();
                        match dst.advance(copied) {
                            Some(d) if !d.is_empty() => dst = d,
                            _ => return Ok(total),
                        }
                    }
                    Err(e) => {
                        let mut token = unsafe { CleanLockToken::new() };
                        let mut inner = self.inner.lock(token.token());
                        while let Some(item) = items.pop() {
                            inner.push_front(item);
                        }
                        return if total > 0 { Ok(total) } else { Err(e) };
                    }
                }
                let cap2 = core::cmp::min(dst.len() / size_of::<T>(), MAX_RECEIVE_BATCH);
                if cap2 == 0 {
                    return Ok(total);
                }
                let mut token = unsafe { CleanLockToken::new() };
                let mut inner = self.inner.lock(token.token());
                let n = core::cmp::min(inner.len(), cap2);
                if n == 0 {
                    return Ok(total);
                }
                items.extend(inner.drain(..n));
            }
        }
        // send() wakes one waiter. If that was us and a signal interrupted
        // us at the same time, hand the wake-up on so the queued item isn't
        // left with every other receiver asleep.
        let pending = !self.inner.lock(token.token()).is_empty();
        if pending {
            self.condition.notify_one_locked(token.token().downgrade());
        }
        Err(Error::new(EINTR))
    }

    pub fn send(&self, value: T, token: &mut CleanLockToken) -> usize {
        self.send_locked(value, token.token().downgrade())
    }

    pub fn send_locked(&self, value: T, mut token: LockToken<'_, L1>) -> usize {
        let len = {
            let mut inner = self.inner.lock(token.token());
            inner.push_back(value);
            inner.len()
        };
        // One item, one receiver: waking every blocked reader (e.g. xhcid's
        // 32 scheme workers) made all but one find the queue empty and block
        // again, per message: ~2.8 ms CPU per USB transfer on the Ultra96.
        self.condition.notify_one_locked(token);
        len
    }
}
