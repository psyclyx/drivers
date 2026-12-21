//! Synchronized TFE 530 pixel capture with one frame lease per pair.
//!
//! ## Ownership
//!
//! Both TFEs share their pinned 32-bit allocations. Two register windows
//! and all storage move into [Controller]. One software lease covers both
//! stripes and all statistics. A single worker serializes operations and
//! retires ordered [Irq] snapshots. Drain handlers before stopping and
//! before any change in frame cadence. Only the paired [IrqHandle] may
//! acknowledge either frontend's status while coupled.
//!
//! ## Capture
//!
//! Configure two IPP crops for the same sensor frame. The caller supplies
//! index selection, overlap or edge processing, clocks and routing. Build
//! [Config] and allocate [Layout::bytes]. Start both TFEs, queue frames,
//! then resume the IPP slave before its master. [Controller::submit_cdm]
//! writes both sets of commands into one dispatcher list. After the
//! common composite interrupt, check [Controller::pending] or wait for
//! the whole frame. Consume each shared image once, and access the
//! separate statistics from each side as needed.
//!
//! ## Recovery
//!
//! Halt upstream traffic, stop external dispatch and synchronize the two
//! interrupt sources before stop or recovery. A peer error or mismatch
//! retains the entire frame. Reset both TFEs, or externally isolate both
//! bus masters before reusing the mapping after removal.

mod ctrl;
mod frame;
mod irq;
mod layout;
#[cfg(kani)]
mod proofs;
pub use ctrl::Controller;
pub use irq::{Irq, IrqHandle};
pub use layout::{Config, Layout, Side};
