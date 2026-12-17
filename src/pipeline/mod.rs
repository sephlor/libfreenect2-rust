//! What the color and depth pipelines share: the packet source and the
//! source thread's loop, the one-slot mailbox between threads, and joining
//! the pipeline threads.

pub(crate) mod mailbox;
mod source;

use std::thread::JoinHandle;

use log::error;
pub(crate) use source::{Next, PacketSource, Policy, run_source};

use crate::error::{self, Error};

/// Waits for a pipeline thread, if it's still there, and logs how it failed.
pub(crate) fn join(
    handle: Option<JoinHandle<error::Result<()>>>,
    name: &'static str,
) -> error::Result<()> {
    let Some(handle) = handle else {
        return Ok(());
    };
    let result = handle.join().unwrap_or(Err(Error::ThreadPanicked(name)));
    if let Err(e) = &result {
        error!("{name} thread failed: {e}");
    }
    result
}
