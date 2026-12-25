use alloc::collections::VecDeque;
use syscall::{EAGAIN, EINTR};

use crate::{
    sync::{CleanLockToken, LockToken, Mutex, WaitCondition, L1, L2},
    syscall::{
        error::{Error, Result, EINVAL},
        usercopy::UserSliceWo,
    },
};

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

            let (s1, s2) = inner.as_slices();
            let s1_bytes =
                unsafe { core::slice::from_raw_parts(s1.as_ptr().cast::<u8>(), size_of_val(s1)) };
            let s2_bytes =
                unsafe { core::slice::from_raw_parts(s2.as_ptr().cast::<u8>(), size_of_val(s2)) };

            let mut bytes_copied = buf.copy_common_bytes_from_slice(s1_bytes)?;

            if let Some(buf_for_s2) = buf.advance(s1_bytes.len()) {
                bytes_copied += buf_for_s2.copy_common_bytes_from_slice(s2_bytes)?;
            }

            let _ = inner.drain(..bytes_copied / size_of::<T>());

            return Ok(bytes_copied);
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
