//! # halos-aoc-audio
//!
//! Audio firmware client for Google AoC service queues and rings.
//! Implements packed control messages, PCM playback and capture,
//! compressed offload, signal routing and telephony controls.
//!
//! ## Layers
//!
//! [`command`] describes the service ABI. [`Client`] sequences bounded
//! command exchanges. [`wire`] validates PCM and codec formats. [`Playback`]
//! and [`Capture`] manage endpoint state. [`Data`] moves audio through a
//! stream service. [`mixer`] handles microphones, routing, sidetone and
//! external audio interfaces. [`serial`] derives backend pin geometry
//! and codec clock requests.
//!
//! ## Who owns what
//!
//! The platform supplies the running firmware, its service bindings,
//! packet workspace and any external audio controller. Maintain one
//! [`Link`] per control queue across leases and one [`Data`] per stream
//! ring. The host selects source and sink IDs and owns shared codec power,
//! routing policy, call state, PCM buffers and period callbacks.
//!
//! ## Concurrency contract
//!
//! Serialize requests on each control service. Hold a queue lease only
//! for a control operation. Data paths use independently borrowed rings
//! and never sleep. Run commands in a sleepable control worker. Quiesce
//! PCM and discard handles when the remote firmware resets.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Link::new`, `Playback::new`, `Capture::new` | aoc_audio_open |
//! | handoff | `Link::bind`, `Data::new` | alloc_aoc_audio_service |
//! | configure | `prepare`, `bind` | aoc_audio_set_params, aoc_audio_path_open |
//! | start | `start` | aoc_audio_start |
//! | run | `write`, `read`, `progress` | aoc_audio_write, aoc_audio_read, aoc_pcm_update_pos |
//! | stop | `stop`, `close` | aoc_audio_stop, aoc_audio_close |
//! | recover | reset ring, rebind and prepare | aoc_pcm_reset_handler |
//!
//! ## Wiring it into a kernel
//!
//! Open an `ipc::Packet` for the control direction and lend it to a link.
//! Use an `ipc::Stream` lease for audio. Start with a clean ring, then
//! prepare formats, bind sinks, queue samples and start. Poll `progress`
//! after service interrupts or on a timer. Drain or stop, release the
//! routes and close before freeing buffers. Flush capture data after
//! reconfiguration and reset a stopped output ring before re-preparing.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "aoc-audio";
pub mod capture;
pub mod command;
pub mod ctrl;
pub mod data;
pub mod detector;
pub mod error;
pub mod event;
pub mod external;
pub mod mapped;
pub mod mixer;
pub mod playback;
pub mod processing;
#[cfg(kani)]
mod proofs;
pub mod serial;
pub mod voice;
pub mod wire;
pub use capture::{Capture, CaptureConfig, Path};
pub use command::{Command, Service};
pub use ctrl::{Client, Link, Pending, Timeouts};
pub use data::{Data, Direction, Progress};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use mapped::Mapped;
pub use playback::{Playback, PlaybackConfig};
pub use wire::{Buffer, Format, Sample, State};
