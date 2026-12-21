//! Exynos SST DisplayPort transmitter.
//!
//! ## Layers
//!
//! [`regs`] describes the LINK and SST1 aperture. [`wire`] encodes
//! transport and stream settings. [`aux`] handles native and I²C-over-AUX
//! messages. [`training`] controls the receiver and the main link.
//! [`video`] and [`audio`] control a single stream. [`service`] handles
//! downstream notifications and compliance tests. [`irq`] decodes local
//! interrupts. [`integrity`] connects the link integrity engines.
//!
//! ## Who owns what
//!
//! The caller owns Type-C negotiation, connector policy, clocks, USB/DP
//! lane sharing, the PHY, scanout and all PCM buffers. It fulfills each
//! bounded [`Request`] before acknowledging it. A rejected operation leaves
//! the previous vote intact. Cancellation makes power or lane ownership
//! uncertain until the provider confirms release. The source owns
//! the clock mux, PCS, AUX engine and SST registers.
//!
//! ## Concurrency contract
//!
//! Serialize calls on one [`Controller`] with the providers and sink
//! hotplug events. Only [`Interrupts::take_irq`] may run concurrently.
//! Keep clocks and mappings live until all snapshots have drained.
//! After cancelling an operation, finish audio shutdown if needed and
//! call [`Controller::stop`] before restarting. Keep the same DMA
//! channel and its buffers pinned until [`Controller::stop_audio`] has
//! halted it or the caller has isolated the device.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates without register access |
//! | handoff / reset | [`Controller::start`] votes power and enables AUX |
//! | configure | [`Controller::probe`], [`Controller::read_edid`], [`Controller::train`] |
//! | start | [`Controller::video`], optional [`Controller::start_audio`] |
//! | stop | [`Controller::stop_audio`], [`Controller::stop_video`], [`Controller::stop`] |
//! | recover | retrain on loss, retry stop on error, [`Controller::release_removed`] after isolation |
//!
//! ## Wiring it into a kernel
//!
//! Route HPD attention to [`Controller::service`]. Notify the display
//! owner of a topology change before reprobing. For a lost link stop
//! DMA and scanout before training again. Map the audio FIFO in the DMA
//! engine's address space. Call [`Controller::completed`] after each
//! DMA period event and publish the next period before the ring wraps.
//! Use [`integrity::Protected`] for CRC access through the secure monitor.
//! The authentication owner controls the protected session.
#![no_std]
#![forbid(unsafe_code)]

pub mod audio;
pub mod aux;
pub mod ctrl;
pub mod error;
pub mod integrity;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod service;
pub mod training;
pub mod video;
pub mod wire;
pub use audio::{AudioState, FifoStatus, Playback};
pub use ctrl::{Config, Controller, Request, Resource, State, Timeouts};
use dp::{Drive, Lanes, Link, Pattern, Rate, Sink, Status, alt::Pin};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use fb::{Edid, Mode};
pub use integrity::{Cipher, Monitor};
pub use irq::{Events, Interrupts, Notice, Snapshot};
pub use service::{Action, Service, Test};
pub use training::{Capabilities, Training};
pub use wire::{Audio, Depth, Format, Picture, Product, Quality, Sampling, Video};
/// Diagnostic component name.
pub const DEVICE: &str = "exynos-dp";
