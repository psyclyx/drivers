//! # halos-q6audio
//!
//! Qualcomm QDSP6 audio services over APR. Linux counterparts live in
//! techpack/audio/dsp/{q6core,q6afe,q6adm,q6asm}.c.
//!
//! ## Layers
//!
//! The `q6` crate owns AVS payloads and `apr` owns their envelope.
//! `ipc::Packet` carries one complete, unpadded datagram. This crate
//! coordinates command ownership, data events, DMA and clock votes.
//! [`bluetooth`] manages SlimBus compression and AVCS module leases.
//! [`serial`] translates MI2S and TDM frames to AFE port parameters.
//! [`auxiliary`] leases paired mono PCM ports and their shared clocks.
//! [`Spdif`] controls optical and coaxial playback and capture.
//! [`Transcoder`] pairs two DMA queues on one ASM memory stream.
//! [`Loopback`] owns a device-to-device path through ASM and ADM.
//! [`proxy`] owns real-time DMA periods on AFE host ports.
//!
//! ## Who owns what
//!
//! The caller boots the DSP and owns power, service discovery, GLINK,
//! memory allocation, DSP-visible addressing and policy. Keep one
//! [`Controller`] per APR audio channel, across packet endpoint leases.
//! It borrows the packet scratch space and event queue. Never share those
//! ports with another APR client without an external demultiplexer.
//!
//! ## Concurrency contract
//!
//! A [`Client`] exclusively leases the controller and packet transport.
//! Only one control command is outstanding. DMA requests are independently
//! tagged and may complete in any order. Interrupt handlers can drive the
//! nonblocking interface. Bounded control waits queue unsolicited notices.
//! Keep DMA storage pinned until release or a confirmed DSP reset.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | q6core_init |
//! | Handoff and start | [`Client::start`] | q6core_is_adsp_ready |
//! | Configure | [`Client::command`] | q6afe_set_params |
//! | Run | [`Client::receive`] | q6asm_callback |
//! | Stop | [`Controller::stop`] | q6asm_audio_client_free |
//! | Recover | [`Controller::after_reset`] | RESET_EVENTS |
//!
//! ## Wiring it into a kernel
//!
//! Bind an `ipc::Packet` for `apr::AUDIO_CHANNEL`. Start the services,
//! apply the caller's clock and codec configuration, then configure the
//! front end, device and stream. Consume queued notices after each
//! control operation. If a command loses its reply, reset the DSP before
//! reusing remote resources. See the crate README for the full sequence.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "q6audio";
pub mod bluetooth;
mod control;
pub mod error;
#[cfg(kani)]
mod proofs;
mod protocol;
pub mod proxy;
pub use control::{Client, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use protocol::{Config, Firmware, Notice, Payload, Ticket, Timeouts};

mod clocks;
mod device;
mod loopback;
mod memory;
pub use loopback::{Loopback, Window};
pub mod auxiliary;
pub mod serial;
pub use clocks::{Clocks, Gates, Source};
pub use device::{DeviceState, Events, FrontEnd, Processor, Sidetone, Spdif};
pub use memory::Mapping;
mod session;
mod stream;
pub use session::{Controls, Session, StreamState};
pub use stream::{Completion, Gapless, GaplessEvent, Stream, Tag, Transcoder, Transition};
mod shared;
pub use shared::{Progress, SharedFormat, SharedStream};
