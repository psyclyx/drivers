//! # halos-exynos-dbgc
//!
//! Samsung DBGC firmware mailbox and dynamic plugin channels.
//!
//! ## Layers
//!
//! [wire] describes shared-register assignments and flags. [Controller]
//! uses [gs_mailbox] for interrupt and doorbell registers. A bound [Port]
//! implements [ipc::Rpc] for a plugin of the negotiated length.
//! [ehld] links ELD firmware with pinned counters and snapshot words.
//!
//! ## Who owns what
//!
//! Map a powered mailbox with its actual shared-register span. Firmware
//! allocates each plugin a channel and a disjoint set of shared words.
//! Keep mappings and any buffers named by a command until its completion.
//!
//! ## Concurrency contract
//!
//! Serialize framework operations. Distinct plugin channels can have
//! outstanding requests at the same time. Use one interrupt consumer per
//! channel. Stop split IRQ consumers before changing channel assignments.
//! Resume interrupted waits with [Controller::finish] using the original
//! [Ticket]. The transport has no remote sequence number. Never recycle
//! a slot with an unconsumed completion.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | adv_tracer_ipc_init |
//! | handoff | `start` | adv_tracer_ipc_channel_probe |
//! | configure | `open` | adv_tracer_ipc_request_channel |
//! | run | `submit`, `poll`, `finish` | adv_tracer_ipc_send_data_polling |
//! | irq | `take_irq`, `on_irq` | adv_tracer_ipc_irq_handler |
//! | stop | `close`, `stop` | adv_tracer_ipc_release_channel |
//! | recover | `recover`, `after_reset` | eat_ipc_dbgc_panic |
//!
//! ## Wiring it into a kernel
//!
//! Start once after a cold boot. Use the returned [Channel] to submit
//! frames, or lend a [Port] to a typed service. Drain [Notice] values
//! before closing a channel. After a DBGC fault, stop dependent users
//! before cycling the debug core and reacquiring all plugin channels.
#![no_std]
#![forbid(unsafe_code)]
pub mod channel;
pub mod ctrl;
pub mod ehld;
pub mod error;
pub mod plugins;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use channel::{Irq, IrqHandle, Notice, Port, Ticket};
pub use ctrl::{Config, Controller, Power, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use gs_mailbox::Half;
pub use wire::{Channel, Message, Mode, Plugin};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-dbgc";
