//! # halos-qcom-fastrpc
//!
//! Qualcomm FastRPC over one bound GLINK/RPMsg endpoint. Supports multiple
//! host sessions, disjoint context banks, asynchronous calls, dynamic
//! and static process initialization, mapped buffers and DMA handles.
//!
//! ## Layers
//!
//! [`fastrpc`] defines SMQ packets and argument records. [`Controller`]
//! owns one transport edge with caller-supplied [`Session`] identities,
//! [`Region`] mappings and [`Slot`] workspaces. A [`Ticket`] follows each
//! job from preparation through completion and retirement.
//!
//! ## Who owns what
//!
//! The kernel authenticates clients, validates file ownership, authorizes
//! process attributes, and supplies dedicated IOMMU mappings or physical
//! pages. It retains all mappings and VM assignments during remote ownership.
//! This driver publishes DMA metadata, validates responses, tracks references
//! and controls when a buffer can be returned. CPU addresses are never
//! derived from firmware words.
//!
//! ## Concurrency contract
//!
//! Serialize operations on an edge. Separate slots can execute concurrently.
//! A region is exclusive to one job until retirement. Aliases within a job
//! can share a registered region. Use a single dispatcher for every session
//! on the channel. A dropped wait leaves its ticket live. Peer loss requires
//! quiescence and reset before memory reuse.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | fastrpc_session_alloc |
//! | Online | [`Controller::start`] | fastrpc_channel_open |
//! | Prepare | [`Controller::begin`] | context_alloc, get_args |
//! | Publish | [`Controller::try_send`] | fastrpc_invoke_send |
//! | Dispatch | [`Controller::poll`] | fastrpc_rpmsg_callback |
//! | Wait | [`Controller::wait`] | fastrpc_wait_for_completion |
//! | Retire | [`Controller::retire`] | put_args, context_free |
//! | Shutdown | [`Controller::stop`] | fastrpc_file_free |
//! | Protection domain restart | [`Controller::report`], [`Controller::after_service_reset`] | fastrpc_pdr_notifier_cb |
//! | Recover | [`Controller::after_reset`] | fastrpc_rpmsg_remove |
//!
//! ## Wiring it into a kernel
//!
//! Bind [`fastrpc::CHANNEL`] on the selected remote edge. Use one
//! [`Session`] for each authorized client and one workspace per concurrent
//! job. Run an attach or create operation before invoking non-reserved
//! remote handles. Reap only completed tickets, release process mappings and
//! the process itself before closing the transport. Retain persistent static
//! heaps until the remote subsystem resets. Linux references are
//! drivers/char/adsprpc.c and drivers/misc/fastrpc.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-fastrpc";
mod argument;
mod completion;
mod control;
pub mod error;
mod job;
mod memory;
#[cfg(kani)]
mod proofs;
mod request;
pub use argument::{Record, Slot};
pub use control::{Config, Controller, State, Timeouts, pdr};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use fastrpc::{
    Domain, Process, Protocol, Space,
    service::{Attributes, Mapping, Mode, Pages},
};
pub use job::{Completion, Event, Phase, Ticket, Value};
pub use memory::{Buffers, Lease, Region};
pub use request::{Access, Create, Identity, Input, Method, Operation, Output, Session, Span};
