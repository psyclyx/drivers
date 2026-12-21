//! Samsung VOTF token transport between camera and media IP.
//!
//! # Layers
//!
//! [wire] checks size fields and ring packet encodings. [Module] resolves
//! service layouts. [Controller] drives C2SERV and C2AGENT from [hw::Mmio].
//!
//! # Who owns what
//!
//! The caller maps and powers each IP, supplies ring IDs and coordinates
//! producer and consumer DMA. The controller owns register programming
//! and exclusive service claims on its local IPs. [Service::input] and
//! [Service::output] describe links to independently managed IPs.
//!
//! # Concurrency
//!
//! One mutable owner serializes updates, diagnostics and packet injection.
//! Image engines own their interrupts. This control block uses polling.
//! Quiesce both ends before changing or retiring their route.
//!
//! # Lifecycle
//!
//! | Phase | Operation |
//! | --- | --- |
//! | Attach | [Controller::new] validates the local nodes |
//! | Handoff | [Controller::start] checks that all ring gates are idle |
//! | Reset | Reset each optional wrapper before ring creation |
//! | Configure | Select immediate set A and disable unclaimed services |
//! | Start | [Controller::connect] arms a reader before its writer |
//! | Stop | [Controller::disconnect] drains one route, [Controller::stop] drains and resets the local nodes |
//! | Recover | Quiesce producers and consumers, then [Controller::recover] resets all nodes |
//!
//! ## Wiring it into a kernel
//!
//! Bind each service to its endpoint and wrapper before creating a ring.
//! Connect the downstream consumer before unblocking incoming frames.
//! Stop the source before dismantling a route.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Stable diagnostic identifier.
pub const DEVICE: &str = "pablo-votf";

mod config;
mod ctrl;
pub mod error;
mod link;
pub mod regs;
mod status;
pub mod wire;

pub use config::{Addressing, Config, Module, Node, Timeouts};
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use status::{Observation, Status};
pub use wire::{Crop, Endpoint, LineReader, Rate, Recovery, Route, Service, Sink, Sizes, Unit};

#[cfg(kani)]
mod proofs;
