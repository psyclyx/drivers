//! Qualcomm GLINK native transport over SMEM and RPM message RAM.
//!
//! ## Layers
//!
//! [wire] defines the native v1 command format. [fifo] handles circular
//! FIFOs using [memory] for either coherent SMEM or word-only [Rpm].
//! [Channel] tracks the two channel IDs, local receive buffers, remote
//! intents and in-flight fragments. [Controller] negotiates the edge and
//! services all channels. [Port] implements [ipc::Packet] for a client.
//!
//! ## Who owns what
//!
//! The caller supplies coherent SMEM or an RPM window, an IPCC doorbell,
//! channel names and the payload buffers in [Slot]s. Storage and channel
//! limits are caller-selected. The transport retains no client I/O buffers
//! beyond a call. Large outgoing messages can use a channel's staging area.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qcom_glink_native_probe |
//! | configure | `start_smem`, `start_spss`, `start_rpm` | qcom_glink_smem_register, qcom_glink_spss_register, glink_rpm_probe |
//! | handoff | `discover`, `request`, `connect` | qcom_glink_create_local |
//! | run | `pump`, `port` | qcom_glink_native_intr, __qcom_glink_send |
//! | stop | `close`, `stop` | qcom_glink_send_close_req |
//! | recover | `after_reset` | qcom_glink_native_remove |
//!
//! ## Concurrency contract
//!
//! One dispatcher per edge. Claim the IPCC route in the IRQ handler,
//! then call `pump` in owner context until idle or until the caller's
//! budget expires. The port API also services the edge during polling.
//! Other channels can receive while one client waits. Consume their
//! messages regularly to return intents. Quiesce both processors before
//! reinitializing FIFO cursors. A failed or reset edge invalidates all
//! channel and intent IDs.
//!
//! ## Wiring it into a kernel
//!
//! Map both FIFO directions and route the corresponding doorbell to an
//! edge worker. Establish receive intents before allowing client traffic
//! on intent-based channels. Propagate peer restarts to all borrowers.
#![no_std]
#![forbid(unsafe_code)]
pub mod channel;
pub mod ctrl;
pub mod error;
pub mod fifo;
mod kept;
pub mod memory;
pub mod port;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use channel::{Channel, ChannelState, Slot};
pub use ctrl::{Config, Controller, Event, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use memory::Rpm;
pub use port::Port;
pub use wire::{Name, Signals};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-glink";
