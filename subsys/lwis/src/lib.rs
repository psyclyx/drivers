//! # halos-lwis
//!
//! Google Lightweight Imaging Subsystem event delivery, transaction
//! triggers, completion fences and periodic I/O scheduling.
//!
//! ## Layers
//!
//! [`event`] encodes device-scoped IDs and owns event counters and
//! subscriptions. [`queue`] supplies client FIFOs. [`trigger`] combines
//! events and fence status. [`schedule`] selects work without waiting.
//! [`top`] implements the top device scratch window.
//!
//! ## Who owns what
//!
//! One [`Broker`] borrows a caller-provided event table. A device
//! implements [`Source`] for hardware IRQ mask changes. The caller
//! supplies clients, transaction programs, clocks, fence tokens and
//! result storage. [`Scheduler`] retains program handles and borrowed
//! trigger lists in bounded slots.
//!
//! ## Concurrency contract
//!
//! Serialize each broker, client queue and scheduler externally. Feed
//! interrupt snapshots to their owner before changing subscriptions.
//! No locks, allocations, hardware waits or implicit worker threads.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Subscribe | [`Broker::set`] | lwis_client_event_control_set |
//! | Submit | [`Scheduler::submit`] | lwis_transaction_submit_locked |
//! | Emit | [`Broker::emit`] | lwis_device_event_emit |
//! | Trigger | [`Scheduler::event`] | lwis_transaction_event_trigger |
//! | Dispatch | [`Scheduler::dispatch`] | lwis_process_transactions_in_queue |
//! | Complete | [`Scheduler::finish`] | process_transaction |
//! | Release | [`Broker::close`] | lwis_client_event_states_clear |
//!
//! ## Wiring it into a kernel
//!
//! Forward each [`Delivery`] to interested clients, including subscribers
//! on other devices. Forward the same events to the scheduler even when
//! no client requests a queued copy. Dispatch ready programs to a device
//! driver. Publish their results before signaling completion fences.
//! This API uses typed values and never dereferences userspace pointers.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic subsystem name.
pub const DEVICE: &str = "lwis";
pub mod event;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod schedule;
pub mod top;
pub mod trigger;
pub use event::{
    Broker, Control, Delivery, Event, EventError, EventId, Flags, Source, Subscription, Tracker,
};
pub use queue::{ClientQueue, Envelope};
pub use schedule::{Completion, Context, Dispatch, Id, Request, ScheduleError, Scheduler, Ticket};
pub use top::Scratch;
pub use trigger::{Combine, Condition, Counter, Fence, FenceStatus, Input, Outcome, Trigger};
