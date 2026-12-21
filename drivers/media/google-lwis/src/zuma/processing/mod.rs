//! One-shot Google ISP processing, packet DMA and completion leases.
//!
//! ## Contract
//!
//! The driver owns the published interrupt banks and the lifetime of
//! the provided DMA ranges. The caller supplies the authenticated
//! register setup, packet contents, address bindings and trigger for
//! the selected hardware revision. No command opcode or pixel format is
//! inferred from an interrupt name. Configure exactly one frame and put
//! the terminal PDMA IRQ command last. Select every enabled output that
//! signals a completion. The configured frame-end and output events must
//! retire that stage's outstanding hardware accesses.
//!
//! ## Ownership
//!
//! Use one [Processor] and [crate::Controller] per independently owned
//! [Stage]. Enable shared diagnostics on one front-end owner only. If
//! several contexts run concurrently, forward fatal shared diagnostics
//! to all owners by quiescing those contexts before any outstanding
//! DMA lease can be consumed. Observe a single reader for any W1C source.
//!
//! ## Lifecycle
//!
//! Call [Processor::start], [Processor::configure] and
//! [Processor::submit] in that order. Feed fresh interrupt snapshots or
//! use [Processor::finish]. A missing, repeated or ambiguous completion
//! keeps the mappings live. Stop external producers before issuing an
//! available abort. When the IP cannot acknowledge, externally quiesce
//! all bus masters before [Processor::after_reset].

mod ctrl;
mod irq;
mod memory;
#[cfg(kani)]
mod proofs;
mod stage;
mod status;

pub use super::{Completion, Frame, Pointer, State};
pub use ctrl::Processor;
pub use irq::{Irq, IrqHandle};
pub use memory::{Binding, Patch, Role, Slot};
pub use stage::{Alignment, Bayer, Front, MAX, Scale, Stage};
pub use status::Status;
