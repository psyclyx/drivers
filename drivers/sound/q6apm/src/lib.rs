//! # halos-q6apm
//!
//! Qualcomm AudioReach clients over GPR. Linux counterparts are mainline
//! `sound/soc/qcom/qdsp6/{q6apm,audioreach,q6prm,q6apm-dai}.c` and the
//! vendor `audio-kernel/dsp/{spf-core,audio_prm}.c`.
//!
//! ## Layers
//!
//! The `audioreach` crate owns message payloads and `gpr` their envelope.
//! `ipc::Packet` carries one complete datagram. This crate coordinates
//! command ownership, graph lifecycles, DMA and resource votes.
//! [`Graph`] opens and runs one use case. [`Stream`] exchanges tagged
//! periods and [`SharedStream`] a free-running ring. [`Votes`] counts
//! clock, core and sleep votes. [`Clocks`] serves the codec macros.
//! [`relay`] checks and translates user-space packets.
//!
//! ## Who owns what
//!
//! The caller boots the DSP and owns power, the GLINK channel, memory,
//! DSP addressing, graph descriptions and calibration. Keep one
//! [`Controller`] per GPR channel, across packet endpoint leases. On this
//! phone user space opens most graphs through the packet service. The
//! kernel then needs only readiness, votes and the relay.
//!
//! ## Concurrency contract
//!
//! A [`Client`] exclusively leases the controller and the transport.
//! Only one control command is outstanding. Periods are tagged and may
//! complete in any order. Control waits queue unsolicited notices. Keep
//! DMA storage pinned until release or a confirmed DSP reset.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | spf_core_probe |
//! | Handoff and start | [`Client::start`] | spf_core_is_apm_ready |
//! | Configure | [`Graph::open`], [`Graph::set`] | q6apm_graph_open |
//! | Run | [`Graph::start`], [`Client::receive`] | q6apm_graph_start |
//! | Stop | [`Graph::close`], [`Controller::stop`] | q6apm_graph_close |
//! | Recover | [`Controller::after_reset`] | gpr_notifier_service_cb |
//!
//! ## Wiring it into a kernel
//!
//! Bind an `ipc::Packet` for the `qcom-gpr` ports of the vendor kernel.
//! Start the client, take the clock votes of the interface, then open,
//! configure, prepare and start the graph. Consume queued notices after
//! each control operation. If a command loses its reply, reset the DSP
//! before reusing remote resources. See the crate README for the sequence.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "q6apm";
mod control;
pub mod error;
mod graph;
mod memory;
#[cfg(kani)]
mod proofs;
mod protocol;
pub mod relay;
mod shared;
mod stream;
mod votes;
pub use control::{Client, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use graph::{Graph, GraphState};
pub use memory::Mapping;
pub use protocol::{Config, Notice, Payload, Ticket, Timeouts};
pub use shared::{Layout, Progress, SharedStream};
pub use stream::{Completion, Direction, Mark, Stream, Tag};
pub use votes::{BitClock, Clocks, Gates, Votes};
