use alloc::sync::Arc;
use core::{
    hash::{Hash, Hasher},
    sync::atomic::{AtomicUsize, Ordering},
};
use hashbrown::{hash_map::DefaultHashBuilder, HashMap};
use smallvec::SmallVec;
use syscall::{data::GlobalSchemes, EAGAIN, EINTR};

use crate::{
    context,
    scheme::{self, FileHandle, SchemeExt, SchemeId},
    sync::{
        CleanLockToken, LockToken, Mutex, RwLock, RwLockReadGuard, RwLockWriteGuard, WaitQueue, L0,
        L1, L2,
    },
    syscall::{
        data::Event,
        error::{Error, Result, EBADF},
        flag::EventFlags,
        usercopy::UserSliceWo,
    },
};

int_like!(EventQueueId, AtomicEventQueueId, usize, AtomicUsize);

pub struct EventQueue {
    id: EventQueueId,
    queue: WaitQueue<Event>,
    timeout_opt: Mutex<L1, Option<usize>>,
}

impl EventQueue {
    pub fn new(id: EventQueueId) -> EventQueue {
        EventQueue {
            id,
            queue: WaitQueue::new(),
            timeout_opt: Mutex::new(None),
        }
    }

    pub fn is_currently_empty(&self, token: &mut CleanLockToken) -> bool {
        self.queue.is_currently_empty(token)
    }

    pub fn read(&self, buf: UserSliceWo, block: bool, token: &mut CleanLockToken) -> Result<usize> {
        if block {
            // timeout is one-time hit
            let timeout = self.timeout_opt.lock(token.token()).take();
            if let Some(timeout) = timeout {
                return self.read_with_timeout(buf, timeout, token);
            }
        }

        self.queue
            .receive_into_user(buf, block, "EventQueue::read", token)
    }

    pub fn read_with_timeout(
        &self,
        buf: UserSliceWo,
        timeout: usize,
        token: &mut CleanLockToken,
    ) -> Result<usize> {
        // if zero, instant timeout
        let block = timeout > 0;
        let mut deadline = 0;
        if block {
            let mut time = crate::time::monotonic(token);
            time += timeout as u128 * 1_000_000;
            deadline = time;
            context::current().write(token.token()).wake = Some(time);
        }
        let mut r;
        loop {
            r = self
                .queue
                .receive_into_user(buf, block, "EventQueue::read_with_timeout", token);
            // A wakeup before the deadline that no signal explains must not report a timeout or EINTR early
            // (OxAIde-OS/kernel#18): wait for the rest of the time.
            if block
                && matches!(r, Err(Error { errno: EINTR }))
                && crate::time::monotonic(token) < deadline
            {
                let ctx = context::current();
                let signalled = ctx
                    .read(token.token())
                    .sigcontrol()
                    .is_some_and(|(tctl, pctl, _)| tctl.currently_pending_unblocked(pctl) != 0);
                if !signalled {
                    // `wake` may have been taken or kept by the scheduler: arm it again
                    ctx.write(token.token()).wake = Some(deadline);
                    crate::syscall::time::note_early_reblock("event timeout", crate::time::monotonic(token), deadline);
                    continue;
                }
            }
            break;
        }
        match (r, block) {
            (Ok(r), _) => {
                if block {
                    context::current().write(token.token()).wake = None;
                }
                return Ok(r);
            }
            (err @ Err(Error { errno: EINTR }), true) => {
                let old_wake = context::current().write(token.token()).wake.take();
                // The scheduler clears `wake` on timeout
                if !old_wake.is_none() {
                    return err;
                }
                // proceed writing timeout
            }
            (Err(Error { errno: EAGAIN }), false) => {
                // proceed writing timeout
            }
            (err, _) => return err,
        };

        // TODO: let the scheduler write this for us?
        let event = Event {
            id: syscall::EVENT_TIMEOUT_ID,
            // TODO: it's undefined when flags is written to EVENT_TIMEOUT_ID
            flags: EventFlags::EVENT_READ,
            data: timeout,
        };

        let bytes_copied = buf.copy_common_bytes_from_slice(&event)?;
        Ok(bytes_copied)
    }

    pub fn write(&self, events: &[Event], token: &mut CleanLockToken) -> Result<usize> {
        for event in events {
            if event.id == syscall::EVENT_TIMEOUT_ID {
                if event.flags.is_empty() {
                    self.timeout_opt.lock(token.token()).take();
                } else {
                    *self.timeout_opt.lock(token.token()) = Some(event.data);
                }

                continue;
            }
            let file = {
                let context_ref = context::current();
                let mut context = context_ref.read(token.token());
                let (context, mut token) = context.token_split();
                context
                    .get_file(FileHandle::new(event.id), &mut token)
                    .ok_or(Error::new(EBADF))?
            };

            let (scheme, number) = {
                let description = file.description.read(token.token());
                // TODO: possibly slower than needed
                (
                    description.scheme_ref.upgrade()?.scheme_id(),
                    description.number,
                )
            };

            if scheme == GlobalSchemes::Event.scheme_id() && number == self.id.into() {
                // Do not allow recursively registering the same event queue
                //TODO: should we also disallow event queues that contain this event queue?
                return Err(Error::new(EBADF));
            }

            register(
                RegKey { scheme, number },
                QueueKey {
                    queue: self.id,
                    id: event.id,
                    data: event.data,
                },
                event.flags,
                token,
            );

            if event.flags.is_empty() {
                // Unregistering: events already queued for this registration must not be returned
                // any more (POSIX epoll semantics; a user-space epoll layer such as tokio frees the
                // object behind the event's data pointer after epoll_ctl(DEL), so a stale event is a
                // use-after-free there).
                let id = event.id;
                let removed = self.queue.retain(|queued| queued.id != id, token);
                purge_record(self.id.get(), id, removed);
            }

            let flags = sync(RegKey { scheme, number }, token)?;
            if !flags.is_empty() {
                trigger(scheme, number, flags, token);
            }
        }

        Ok(events.len())
    }

    pub fn into_drop(self, token: LockToken<'_, L1>) {
        self.queue.condition.into_drop_locked(token);
    }
}

pub type EventQueueList = HashMap<EventQueueId, Arc<EventQueue>>;

// Next queue id
static NEXT_QUEUE_ID: AtomicUsize = AtomicUsize::new(0);

/// Get next queue id
pub fn next_queue_id() -> EventQueueId {
    EventQueueId::from(NEXT_QUEUE_ID.fetch_add(1, Ordering::SeqCst))
}

// Current event queues
static QUEUES: RwLock<L2, EventQueueList> =
    RwLock::new(EventQueueList::with_hasher(DefaultHashBuilder::new()));

/// Get the event queues list, const
pub fn queues(token: LockToken<'_, L0>) -> RwLockReadGuard<'_, L2, EventQueueList> {
    QUEUES.read(token)
}

/// Get the event queues list, mutable
pub fn queues_mut(token: LockToken<'_, L0>) -> RwLockWriteGuard<'_, L2, EventQueueList> {
    QUEUES.write(token)
}

#[derive(Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RegKey {
    pub scheme: SchemeId,
    pub number: usize,
}

#[derive(Clone, Debug, PartialOrd, Ord)]
pub struct QueueKey {
    pub queue: EventQueueId,
    pub id: usize,
    pub data: usize,
}

impl PartialEq for QueueKey {
    fn eq(&self, other: &Self) -> bool {
        self.queue == other.queue && self.id == other.id
    }
}

impl Eq for QueueKey {}

impl Hash for QueueKey {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.queue.hash(state);
        self.id.hash(state);
    }
}

type Registry = HashMap<RegKey, HashMap<QueueKey, EventFlags>>;

static REGISTRY: RwLock<L2, Registry> =
    RwLock::new(HashMap::with_hasher(DefaultHashBuilder::new()));

pub fn register(
    reg_key: RegKey,
    queue_key: QueueKey,
    flags: EventFlags,
    token: &mut CleanLockToken,
) {
    let mut registry = REGISTRY.write(token.token());

    let entry = registry.entry(reg_key).or_default();

    if flags.is_empty() {
        entry.remove(&queue_key);
    } else {
        // HashMap::insert keeps the OLD key when an equal one exists, and QueueKey equality ignores
        // `data`: replace the key so a re-registration (epoll_ctl MOD) updates the data token.
        entry.remove(&queue_key);
        entry.insert(queue_key, flags);
    }
}

pub fn sync(reg_key: RegKey, token: &mut CleanLockToken) -> Result<EventFlags> {
    let mut flags = EventFlags::empty();

    {
        let registry = REGISTRY.read(token.token());
        if let Some(queue_list) = registry.get(&reg_key) {
            for (_queue_key, &queue_flags) in queue_list.iter() {
                flags |= queue_flags;
            }
        }
    }

    let scheme = scheme::get_scheme(token.token(), reg_key.scheme)?;

    scheme.fevent(reg_key.number, flags, token)
}

pub fn unregister_file(scheme: SchemeId, number: usize, token: &mut CleanLockToken) {
    let mut registry = REGISTRY.write(token.token());
    registry.remove(&RegKey { scheme, number });
}

pub fn get_event_stat(token: &mut CleanLockToken) -> (usize, usize) {
    let mut regc = 0;
    let mut regl = 0;
    let registry = REGISTRY.read(token.token());
    for (_, v) in registry.iter() {
        regl += v.len();
        regc += 1;
    }
    (regc, regl)
}

pub fn unregister_queue(queue: EventQueueId, token: &mut CleanLockToken) {
    let mut registry = REGISTRY.write(token.token());

    for (_, queue_list) in registry.iter_mut() {
        queue_list.retain(|queue_key, _| queue_key.queue != queue);
    }

    registry.retain(|_, queue_list| !queue_list.is_empty());
}

const MAX_EVENT: usize = 8;

#[must_use]
fn trigger_inner(
    scheme: SchemeId,
    number: usize,
    flags: EventFlags,
    todo: &mut SmallVec<[EventQueueId; MAX_EVENT]>,
    offset: &mut usize,
    mut token: LockToken<'_, L1>,
) -> bool {
    let mut matching_keys: SmallVec<[(QueueKey, EventFlags); MAX_EVENT]> = SmallVec::new();
    let mut full = false;

    {
        let registry = REGISTRY.read(token.token());
        if let Some(queue_list) = registry.get(&RegKey { scheme, number }) {
            for (queue_key, &queue_flags) in queue_list.iter().skip(*offset) {
                let always_deliver = EventFlags::EVENT_HUP | EventFlags::EVENT_ERR;
                let common_flags = flags & (queue_flags | always_deliver);
                if !common_flags.is_empty() {
                    if matching_keys.len() == matching_keys.inline_size() {
                        full = true;
                        break;
                    }
                    matching_keys.push((queue_key.clone(), common_flags));
                }
                *offset += 1;
            }
        }
    }

    while let Some((queue_key, common_flags)) = matching_keys.pop() {
        let Some(queue) = QUEUES.read(token.token()).get(&queue_key.queue).cloned() else {
            continue;
        };

        let event = Event {
            id: queue_key.id,
            flags: common_flags,
            data: queue_key.data,
        };

        todo.push(queue_key.queue);
        queue.queue.send_locked(event, token.token());
        if let Some(queue) = Arc::into_inner(queue) {
            queue.into_drop(token.token());
        }
    }

    full
}

pub fn trigger(scheme: SchemeId, number: usize, flags: EventFlags, token: &mut CleanLockToken) {
    trigger_locked(scheme, number, flags, token.token().downgrade());
}

pub fn trigger_locked(
    scheme: SchemeId,
    number: usize,
    flags: EventFlags,
    mut token: LockToken<'_, L1>,
) {
    let mut todo = SmallVec::<[EventQueueId; MAX_EVENT]>::new();
    let mut done = SmallVec::<[EventQueueId; MAX_EVENT]>::new();

    // First trigger with the original file
    let mut offset = 0;
    while trigger_inner(scheme, number, flags, &mut todo, &mut offset, token.token()) {}

    // Handle triggers on queues
    while let Some(queue_id) = todo.pop() {
        if let Err(insert_idx) = done.binary_search(&queue_id) {
            done.insert(insert_idx, queue_id);
            let mut offset = 0;
            while trigger_inner(
                GlobalSchemes::Event.scheme_id(),
                queue_id.into(),
                EventFlags::EVENT_READ,
                &mut todo,
                &mut offset,
                token.token(),
            ) {}
        }
    }
}

/// Purge statistics (#36): every DEL that dropped queued events is remembered (last 16) so a wedge dump shows
/// whether the purge ate events of a queue whose reader is now idle.
static PURGE_TOTAL: AtomicUsize = AtomicUsize::new(0);
static PURGE_EVENTS: AtomicUsize = AtomicUsize::new(0);
static PURGE_LOG: spin::Mutex<[(usize, usize, usize, u128); 16]> = spin::Mutex::new([(0, 0, 0, 0); 16]);

fn purge_record(queue: usize, id: usize, removed: usize) {
    PURGE_EVENTS.fetch_add(removed, Ordering::Relaxed);
    let n = PURGE_TOTAL.fetch_add(1, Ordering::Relaxed);
    if removed > 0 {
        if let Some(mut log) = PURGE_LOG.try_lock() {
            log[n % 16] = (queue, id, removed, n as u128);
        }
    }
}

/// Event queue diagnostics for the tcowd-starvation dump (#36). Only try-locks: it runs from the scheduler tick.
pub fn debug_dump(token: &mut CleanLockToken) {
    println!(
        "EVENTQ purge: {} DELs dropped {} queued events in total",
        PURGE_TOTAL.load(Ordering::Relaxed),
        PURGE_EVENTS.load(Ordering::Relaxed)
    );
    if let Some(log) = PURGE_LOG.try_lock() {
        for (q, id, n, t) in log.iter() {
            if *n > 0 {
                println!("EVENTQ purge: queue {} fd {} dropped {} (DEL #{})", q, id, n, t);
            }
        }
    }
    let list: alloc::vec::Vec<Arc<EventQueue>> = {
        let mut t0 = token.token();
        let Some(q) = QUEUES.try_read(t0.token()) else {
            println!("EVENTQ: queue list locked");
            return;
        };
        q.values().cloned().collect()
    };
    for q in list {
        let waiters = q.queue.debug_waiters(token);
        let len = q.queue.debug_len(token);
        if waiters.unwrap_or(0) == 0 && len.unwrap_or(0) == 0 {
            continue;
        }
        println!("EVENTQ queue {}: readers {:?} queued {:?}", q.id.get(), waiters, len);
    }
}
