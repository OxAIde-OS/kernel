use core::mem::ManuallyDrop;

use alloc::{
    sync::{Arc, Weak},
    vec::Vec,
};

use crate::{
    context::{self, unblock_context, ContextLock},
    sync::{CleanLockToken, LockToken, Mutex, L1, L2, L3},
};

/// Wakes seen by a waiter still on its wait list without a pending signal (#36).
pub static SPURIOUS_WAKES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

/// Of those, wakes that did not go through `unblock_no_ipi` (`last_unblock` is None).
pub static SPURIOUS_WAKES_NONE: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

#[derive(Debug)]
pub struct WaitCondition {
    contexts: Mutex<L3, Vec<Weak<ContextLock>>>,
}

impl WaitCondition {
    pub const fn new() -> WaitCondition {
        WaitCondition {
            contexts: Mutex::new(Vec::new()),
        }
    }

    /// Diagnostics (#36): number of registered waiters (None if the list is locked).
    pub fn debug_waiters(&self, token: &mut CleanLockToken) -> Option<usize> {
        self.contexts.try_lock(token.token()).map(|g| g.len())
    }

    // Notify all waiters
    pub fn notify(&self, token: &mut CleanLockToken) -> usize {
        self.notify_locked(token.token().downgrade())
    }

    pub fn notify_locked(&self, token: LockToken<'_, L1>) -> usize {
        let mut contexts = self.contexts.lock(token);
        let (contexts, mut token) = contexts.token_split();
        let len = contexts.len();
        while let Some(context_weak) = contexts.pop() {
            if let Some(context_ref) = context_weak.upgrade() {
                unblock_context(&context_ref, &mut token.token());
            }
        }
        len
    }

    /// Wake one waiter (for queues where any one receiver can take the
    /// item). Skips waiters that are gone or no longer blocked (e.g. already
    /// woken by a signal), so the wake-up isn't lost on them.
    pub fn notify_one_locked(&self, token: LockToken<'_, L1>) -> usize {
        let mut contexts = self.contexts.lock(token);
        let (contexts, mut token) = contexts.token_split();
        while !contexts.is_empty() {
            let context_weak = contexts.remove(0);
            if let Some(context_ref) = context_weak.upgrade() {
                if unblock_context(&context_ref, &mut token.token()) {
                    return 1;
                }
            }
        }
        0
    }

    // Notify as though a signal woke the waiters
    pub unsafe fn notify_signal(&self, token: LockToken<'_, L1>) -> usize {
        let mut contexts = self.contexts.lock(token);
        let (contexts, mut token) = contexts.token_split();
        let len = contexts.len();
        for context_weak in contexts.iter() {
            if let Some(context_ref) = context_weak.upgrade() {
                unblock_context(&context_ref, &mut token.token());
            }
        }
        len
    }

    /// Wait until notified. Unlocks guard when blocking is ready. Returns false if resumed by a signal or the notify_signal function.
    /// SAFETY: Caller MUST ensure the given token is coming from the guard. There is no compiler check to do it.
    pub fn wait<'a, T>(
        &self,
        guard: T,
        reason: &'static str,
        token: &'a mut LockToken<'a, L1>,
    ) -> bool {
        let mut token = token.downgrade();
        self.wait_inner(guard, reason, &mut token)
    }

    pub fn wait_inner<'a, T>(
        &self,
        guard: T,
        reason: &'static str,
        token: &'a mut LockToken<'a, L2>,
    ) -> bool {
        let mut had_deadline = false;
        let current_context_ptr = {
            let current_context_ref = context::current();
            // Avoid a context switch between blocking ourselves and adding
            // ourselves to the wait list as otherwise we might miss a wakeup.
            // We cannot add ourselves to the wait list first as that would lead
            // to deadlock if we were woken up immediately.

            let mut token = token.token();
            {
                let context = current_context_ref.upgradeable_read(token.token());
                if context::sigkill_pending(&context) {
                    return false;
                }
                if let Some((control, pctl, _)) = context.sigcontrol()
                    && control.currently_pending_unblocked(pctl) != 0
                {
                    return false;
                }
                had_deadline = context.wake.is_some();
                context.upgrade().block(reason);
            }

            self.contexts
                .lock(token.token())
                .push(Arc::downgrade(&current_context_ref));

            drop(guard);

            // It's perfectly valid to use raw pointers in Safe Rust for comparing...
            Arc::as_ptr(&*current_context_ref)
        };

        {
            // SAFETY: Guaranteed by caller
            let token = unsafe { &mut CleanLockToken::new() };
            context::switch(token);
            // ... and in order for it to be possible to switch back, the context Arc and thus
            // current_context_ptr must continue to be alive (meaningful to check against).
        }

        let mut waited = true;

        {
            let mut contexts = self.contexts.lock(token.token());

            if let Some(index) = contexts
                .iter()
                .position(|c| Weak::as_ptr(c) == current_context_ptr)
            {
                contexts.swap_remove(index);
                waited = false;
                drop(contexts);
                // DEBUG(spurious-eintr): woken while still on this wait list.
                let current_context_ref = context::current();
                let context = current_context_ref.read(token.token());
                let signalled = context.sigcontrol().is_some_and(|(control, pctl, _)| {
                    control.currently_pending_unblocked(pctl) != 0
                });
                // The scheduler clears `wake` when the deadline of a timed wait (poll, event queue read with a
                // timeout) passes: that is the normal timeout wake-up, not a spurious one.
                let timed_out = had_deadline && context.wake.is_none();
                // ContextVerb::Interrupt and the restore after try_stop_context wake the context on purpose.
                let intended = context.intended_wake;
                if !signalled && !timed_out && !intended {
                    let n = SPURIOUS_WAKES.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                    if context.last_unblock.is_none() {
                        SPURIOUS_WAKES_NONE.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                    }
                    if n < 32 || n % 256 == 0 {
                        warn!(
                            "spurious wake #{}: {} (pid {}, cpu {:?}) waiting on {:?} unblocked by {:?}, status {:?}, \
                             had_deadline {}, wake {:?}",
                            n,
                            context.name,
                            context.pid,
                            context.cpu_id,
                            reason,
                            context.last_unblock,
                            context.status,
                            had_deadline,
                            context.wake
                        );
                    }
                }
                drop(context);
                if intended {
                    current_context_ref.write(token.token()).intended_wake = false;
                }
            } else {
                drop(contexts);
                // Signal can still arrive even if already woken up, in that case we want to assume EINTR happened
                let current_context_ref = context::current();
                let context = current_context_ref.read(token.token());
                if context.sigcontrol().is_some_and(|(control, pctl, _)| {
                    control.currently_pending_unblocked(pctl) != 0
                }) {
                    waited = false;
                }
            }
        }

        waited
    }

    pub fn into_drop(self, token: &mut CleanLockToken) {
        self.into_drop_locked(token.token().downgrade());
    }

    pub fn into_drop_locked(self, token: LockToken<'_, L1>) {
        let mut this = ManuallyDrop::new(self);
        this.inner_drop(token);
        unsafe {
            core::ptr::drop_in_place(&mut this.contexts);
        }
    }

    fn inner_drop(&mut self, token: LockToken<'_, L1>) {
        unsafe {
            self.notify_signal(token);
        }
    }
}

impl Drop for WaitCondition {
    fn drop(&mut self) {
        // this drop should never be called
        let mut token = unsafe { CleanLockToken::new() };
        self.inner_drop(token.downgrade());
        #[cfg(feature = "drop_panic")]
        {
            panic!("WaitCondition dropped");
        }
    }
}
