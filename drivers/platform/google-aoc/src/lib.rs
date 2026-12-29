//! # halos-google-aoc
//!
//! Google Always-on Compute firmware handoff, boot and shared-memory
//! services. Linux reference paths are listed in the crate README.
//!
//! ## Layers
//!
//! [`image`] validates signed superbin layout. [`manager`] implements
//! the trusted hardware-manager protocol over a caller-bound packet
//! endpoint. [`ctrl`] owns the request window and reserved memory.
//! [`directory`] validates firmware service metadata. [`port`] implements
//! [`ipc::Packet`], [`ipc::Stream`] and named buffers. [`pair`] combines
//! separate input and output services into a single connection.
//! [`heap`] validates reserved DRAM heaps and [`mapped`] publishes
//! mapped one-way service rings. [`control`] publishes heap grants and
//! application processor sleep notifications on the control queue.
//! [`recovery`] handles PCU reset and sensor rail cycling.
//!
//! ## Who owns what
//!
//! The caller supplies the AOC_REQ MMIO window, the coherent carved-out
//! memory, GSA authentication, a Trusty connection and mailbox routing.
//! Power rails, IOMMU, sensor reset and watchdog IRQ routing remain
//! platform services. Firmware parameters are entirely caller-owned.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | platform_specific_probe |
//! | handoff | `handoff` | aoc_fw_ready |
//! | configure | `stage`, GSA load | _aoc_fw_commit, aoc_fw_authenticate |
//! | run | `start`, `open`, `pair` | aoc_service_core, aoc_ipc_core |
//! | stop | `stop` | GSA_AOC_SHUTDOWN, unload |
//! | recover | `watchdog`, `begin_restart`, `restart` | aoc_watchdog_restart |
//!
//! ## Concurrency contract
//!
//! Serialize controller access across startup, reset and service I/O.
//! Open a short-lived port per service operation. Do not hold one across
//! a remote reset. After a cancelled management RPC rebind the Trusty
//! channel before recovery. Never recycle the carveout before unload.
//!
//! ## Wiring it into a kernel
//!
//! Install the service mappings before publishing an image. Forward the
//! received mailbox channel to the service worker. On a watchdog event,
//! stop clients and close their borrowed endpoints before resetting the
//! remote and rediscovering the directory.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic source.
pub const DEVICE: &str = "google-aoc";
pub mod control;
pub mod ctrl;
pub mod directory;
pub mod error;
pub mod heap;
pub mod image;
pub mod manager;
pub mod mapped;
pub mod pair;
pub mod port;
#[cfg(kani)]
mod proofs;
pub mod recovery;
pub mod regs;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use directory::{Info, Kind, Service};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use image::{Image, Parameter};
pub use pair::{Pair, Route};
pub use port::Port;
