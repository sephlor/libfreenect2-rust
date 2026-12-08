use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{SyncSender, TrySendError};
use std::thread;
use std::time::Duration;

use crate::{DropPolicy, StreamCounters};

/// The sending half of a one-slot channel between pipeline threads.
///
/// Counts items and drops, and stops blocking once the pipeline stops.
pub(crate) struct Sink<T> {
    tx: SyncSender<T>,
    running: Arc<AtomicBool>,
    counters: Arc<StreamCounters>,
    on_item: fn(&StreamCounters),
    on_drop: fn(&StreamCounters),
}

/// The receiver is gone or the pipeline stopped. The caller should stop
/// producing.
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct Closed;

impl<T> Sink<T> {
    const RETRY_INTERVAL: Duration = Duration::from_millis(1);

    /// `on_item` picks the counter incremented for every item sent or
    /// dropped, such as [`StreamCounters::frame_decoded`]. `on_drop` picks
    /// the one [`try_push`](Self::try_push) increments when it drops, such
    /// as [`StreamCounters::frame_dropped`].
    pub(crate) fn new(
        tx: SyncSender<T>,
        running: Arc<AtomicBool>,
        counters: Arc<StreamCounters>,
        on_item: fn(&StreamCounters),
        on_drop: fn(&StreamCounters),
    ) -> Self {
        Self {
            tx,
            running,
            counters,
            on_item,
            on_drop,
        }
    }

    /// Sends if the slot is free, otherwise drops the item and counts it.
    /// Never blocks.
    pub(crate) fn try_push(&self, item: T) -> Result<(), Closed> {
        match self.tx.try_send(item) {
            Ok(()) => {
                (self.on_item)(&self.counters);
                Ok(())
            }
            Err(TrySendError::Full(_)) => {
                (self.on_item)(&self.counters);
                (self.on_drop)(&self.counters);
                Ok(())
            }
            Err(TrySendError::Disconnected(_)) => Err(Closed),
        }
    }

    /// Waits until there's room, unless the pipeline stops first.
    pub(crate) fn push(&self, item: T) -> Result<(), Closed> {
        let mut item = item;
        loop {
            match self.tx.try_send(item) {
                Ok(()) => {
                    (self.on_item)(&self.counters);
                    return Ok(());
                }
                Err(TrySendError::Disconnected(_)) => return Err(Closed),
                Err(TrySendError::Full(returned)) => {
                    if !self.running.load(Ordering::Relaxed) {
                        return Err(Closed);
                    }
                    item = returned;
                    thread::sleep(Self::RETRY_INTERVAL);
                }
            }
        }
    }

    /// Sends with [`try_push`](Self::try_push) or [`push`](Self::push), as
    /// `policy` says.
    pub(crate) fn send(&self, item: T, policy: DropPolicy) -> Result<(), Closed> {
        match policy {
            DropPolicy::Drop => self.try_push(item),
            DropPolicy::Block => self.push(item),
        }
    }

    /// False once the pipeline has stopped. Producers check this between
    /// items.
    pub(crate) fn is_running(&self) -> bool {
        self.running.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc;
    use std::time::Instant;

    use super::*;

    fn sink() -> (
        Sink<u32>,
        mpsc::Receiver<u32>,
        Arc<AtomicBool>,
        Arc<StreamCounters>,
    ) {
        let (tx, rx) = mpsc::sync_channel(1);
        let running = Arc::new(AtomicBool::new(true));
        let counters = Arc::new(StreamCounters::default());
        let sink = Sink::new(
            tx,
            running.clone(),
            counters.clone(),
            StreamCounters::frame_decoded,
            StreamCounters::frame_dropped,
        );
        (sink, rx, running, counters)
    }

    #[test]
    fn try_push_drops_and_counts_when_full() {
        let (sink, rx, _running, counters) = sink();
        assert_eq!(sink.try_push(1), Ok(()));
        assert_eq!(sink.try_push(2), Ok(()));
        assert_eq!(counters.snapshot().frames_decoded, 2);
        assert_eq!(counters.snapshot().frames_dropped, 1);
        assert_eq!(counters.snapshot().packets_dropped, 0);
        assert_eq!(rx.try_recv(), Ok(1));
    }

    #[test]
    fn push_waits_for_room() {
        let (sink, rx, _running, counters) = sink();
        sink.push(1).unwrap();
        let reader = thread::spawn(move || {
            thread::sleep(Duration::from_millis(20));
            (rx.recv().unwrap(), rx.recv().unwrap())
        });
        sink.push(2).unwrap();
        assert_eq!(reader.join().unwrap(), (1, 2));
        assert_eq!(counters.snapshot().frames_dropped, 0);
    }

    #[test]
    fn push_returns_closed_when_stopped() {
        let (sink, _rx, running, _counters) = sink();
        sink.push(1).unwrap();
        let stopper = thread::spawn(move || {
            thread::sleep(Duration::from_millis(20));
            running.store(false, Ordering::Relaxed);
        });
        let start = Instant::now();
        assert_eq!(sink.push(2), Err(Closed));
        assert!(start.elapsed() < Duration::from_secs(1));
        stopper.join().unwrap();
    }

    #[test]
    fn closed_when_receiver_dropped() {
        let (sink, rx, _running, _counters) = sink();
        drop(rx);
        assert_eq!(sink.try_push(1), Err(Closed));
        assert_eq!(sink.push(2), Err(Closed));
    }
}
