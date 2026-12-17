//! A one-slot channel between two pipeline threads.

use std::fmt;
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use crate::RecvError;
use crate::pipeline::Policy;

/// Creates a one-slot channel. `policy` decides what [`Sender::send`] does
/// when the slot is still full.
pub(crate) fn mailbox<T>(policy: Policy) -> (Sender<T>, Receiver<T>) {
    let shared = Arc::new(Shared {
        state: Mutex::new(State {
            slot: None,
            closed: false,
        }),
        changed: Condvar::new(),
    });
    let sender = Sender {
        shared: shared.clone(),
        policy,
    };
    (sender, Receiver { shared })
}

#[derive(Debug)]
struct Shared<T> {
    state: Mutex<State<T>>,
    /// Notified whenever the slot or `closed` changes.
    changed: Condvar,
}

#[derive(Debug)]
struct State<T> {
    slot: Option<T>,
    /// Set when either half drops or a [`Closer`] closes it.
    closed: bool,
}

impl<T> Shared<T> {
    fn lock(&self) -> MutexGuard<'_, State<T>> {
        // nothing panics while holding the lock, but don't let a poisoned
        // lock turn a drop into a panic
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn close(&self) {
        self.lock().closed = true;
        self.changed.notify_all();
    }
}

/// The receiver is gone, so the item wasn't sent.
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct Closed;

/// The sending half of a [`mailbox`].
#[derive(Debug)]
pub(crate) struct Sender<T> {
    shared: Arc<Shared<T>>,
    policy: Policy,
}

impl<T> Sender<T> {
    /// Puts `item` in the slot. If the slot is full, [`Policy::Latest`]
    /// replaces the waiting item and returns it, and [`Policy::Block`] waits
    /// until the receiver takes it.
    pub(crate) fn send(&self, item: T) -> Result<Option<T>, Closed> {
        let mut state = self.shared.lock();
        if self.policy == Policy::Block {
            state = self
                .shared
                .changed
                .wait_while(state, |s| s.slot.is_some() && !s.closed)
                .unwrap_or_else(PoisonError::into_inner);
        }
        if state.closed {
            return Err(Closed);
        }
        let replaced = state.slot.replace(item);
        drop(state);
        self.shared.changed.notify_all();
        Ok(replaced)
    }

    /// Returns a handle that can close this mailbox from another thread.
    pub(crate) fn closer(&self) -> Closer<T> {
        Closer(self.shared.clone())
    }
}

impl<T> Drop for Sender<T> {
    fn drop(&mut self) {
        self.shared.close();
    }
}

/// The receiving half of a [`mailbox`].
#[derive(Debug)]
pub(crate) struct Receiver<T> {
    shared: Arc<Shared<T>>,
}

impl<T> Receiver<T> {
    /// Waits for an item. Fails with [`RecvError::Disconnected`] once the
    /// sender is gone and the slot is empty.
    pub(crate) fn recv(&self) -> Result<T, RecvError> {
        let state = self
            .shared
            .changed
            .wait_while(self.shared.lock(), |s| s.slot.is_none() && !s.closed)
            .unwrap_or_else(PoisonError::into_inner);
        self.take(state)
    }

    /// Like [`recv`](Self::recv), but fails with [`RecvError::Empty`] if
    /// nothing arrives within `timeout`.
    pub(crate) fn recv_timeout(&self, timeout: Duration) -> Result<T, RecvError> {
        let (state, _) = self
            .shared
            .changed
            .wait_timeout_while(self.shared.lock(), timeout, |s| {
                s.slot.is_none() && !s.closed
            })
            .unwrap_or_else(PoisonError::into_inner);
        self.take(state)
    }

    /// Takes the item if there is one, without waiting.
    pub(crate) fn try_recv(&self) -> Result<T, RecvError> {
        self.take(self.shared.lock())
    }

    fn take(&self, mut state: MutexGuard<'_, State<T>>) -> Result<T, RecvError> {
        match state.slot.take() {
            Some(item) => {
                drop(state);
                // a blocked sender can go now
                self.shared.changed.notify_all();
                Ok(item)
            }
            None if state.closed => Err(RecvError::Disconnected),
            None => Err(RecvError::Empty),
        }
    }
}

impl<T> Drop for Receiver<T> {
    fn drop(&mut self) {
        self.shared.close();
    }
}

/// Closes a [`mailbox`] without dropping either half, waking a blocked
/// [`Sender::send`] or [`Receiver::recv`]. The receiver can still take an
/// item already in the slot.
pub(crate) struct Closer<T>(Arc<Shared<T>>);

impl<T> Closer<T> {
    pub(crate) fn close(&self) {
        self.0.close();
    }
}

impl<T> fmt::Debug for Closer<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Closer").finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use std::thread;
    use std::time::Instant;

    use super::*;

    const WAIT: Duration = Duration::from_millis(50);

    #[test]
    fn latest_replaces_and_returns_the_old_item() {
        let (tx, rx) = mailbox(Policy::Latest);
        assert_eq!(tx.send(1), Ok(None));
        assert_eq!(tx.send(2), Ok(Some(1)));
        assert_eq!(rx.try_recv(), Ok(2));
        assert_eq!(rx.try_recv(), Err(RecvError::Empty));
    }

    #[test]
    fn block_waits_until_the_receiver_takes_the_item() {
        let (tx, rx) = mailbox(Policy::Block);
        tx.send(1).unwrap();
        let sender = thread::spawn(move || tx.send(2));
        // with Latest the second send would replace 1, so getting 1 then 2
        // means it waited
        assert_eq!(rx.recv_timeout(Duration::from_secs(1)), Ok(1));
        assert_eq!(rx.recv_timeout(Duration::from_secs(1)), Ok(2));
        assert_eq!(sender.join().unwrap(), Ok(None));
    }

    #[test]
    fn recv_disconnects_after_the_sender_drops_and_the_slot_is_empty() {
        let (tx, rx) = mailbox(Policy::Latest);
        tx.send(1).unwrap();
        drop(tx);
        assert_eq!(rx.recv(), Ok(1));
        assert_eq!(rx.recv(), Err(RecvError::Disconnected));
        assert_eq!(rx.try_recv(), Err(RecvError::Disconnected));
        assert_eq!(rx.recv_timeout(WAIT), Err(RecvError::Disconnected));
    }

    #[test]
    fn recv_wakes_when_the_sender_drops() {
        let (tx, rx) = mailbox::<u32>(Policy::Latest);
        let receiver = thread::spawn(move || rx.recv());
        drop(tx);
        assert_eq!(receiver.join().unwrap(), Err(RecvError::Disconnected));
    }

    #[test]
    fn send_fails_after_the_receiver_drops() {
        for policy in [Policy::Latest, Policy::Block] {
            let (tx, rx) = mailbox(policy);
            drop(rx);
            assert_eq!(tx.send(1), Err(Closed));
        }
    }

    #[test]
    fn closer_wakes_a_blocked_send_and_keeps_the_waiting_item() {
        let (tx, rx) = mailbox(Policy::Block);
        tx.send(1).unwrap();
        let closer = tx.closer();
        let sender = thread::spawn(move || tx.send(2));
        closer.close();
        assert_eq!(sender.join().unwrap(), Err(Closed));
        assert_eq!(rx.recv(), Ok(1));
        assert_eq!(rx.recv(), Err(RecvError::Disconnected));
    }

    #[test]
    fn recv_timeout_returns_empty() {
        let (_tx, rx) = mailbox::<u32>(Policy::Latest);
        let start = Instant::now();
        assert_eq!(rx.recv_timeout(WAIT), Err(RecvError::Empty));
        assert!(start.elapsed() >= WAIT);
    }

    #[test]
    fn blocked_send_wakes_when_the_receiver_drops() {
        let (tx, rx) = mailbox(Policy::Block);
        tx.send(1).unwrap();
        let sender = thread::spawn(move || tx.send(2));
        drop(rx);
        assert_eq!(sender.join().unwrap(), Err(Closed));
    }
}
