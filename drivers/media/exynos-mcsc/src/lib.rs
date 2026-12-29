//! # halos-exynos-mcsc
//!
//! Multichannel image scaling and writeback, Samsung MCSC 11.0.
//!
//! ## Layers
//!
//! [Scale] chooses the primary and post scaler geometries. [Format]
//! describes linear and block-compressed layouts. [Job] combines one
//! raster input with up to five distinct output geometries and batches.
//! [Controller] submits through the shared Pablo command queue.
//!
//! ## Who owns what
//!
//! The driver implements [blit::Engine]. It leases all write destinations
//! and an optional high-frequency read surface in one ticket through
//! frame end or confirmed reset. [Controller::detail_input] lends that
//! surface to a hardware-coordinated writer. Crop, color and buffer
//! descriptions can be released after [Controller::submit] returns.
//!
//! ## Concurrency contract
//!
//! Serialize the owner. A separate interrupt task can use
//! [IrqHandle::take_irq] and pass each snapshot to [Controller::on_irq]
//! once in order. Drain snapshots before reset or frame ID reuse.
//!
//! ## Lifecycle
//!
//! Start, submit, wait or poll, then stop. Use [Controller::recover] for
//! a stalled or failed job. After removal the caller must independently
//! confirm DMA quiescence before reclaiming storage.
//!
//! ## Wiring it into a kernel
//!
//! Map the IP, clocks and IOMMU and connect the external stream and
//! optional hardware flow-control peer. An internal generator can supply
//! test data. [events] also decodes a distinct interrupt layout for users
//! programming the IP outside this driver.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "exynos-mcsc";

mod ctrl;
pub mod error;
pub mod events;
mod format;
mod geometry;
mod job;
mod program;
pub mod regs;
pub use ctrl::{Completion, Controller, IrqHandle};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use format::{Compression, Format, Pixel, Rgb};
pub use geometry::{Axis, Scale, Stage};
pub use job::{Bchs, Flip, Input, Job, Output, Source};
pub use pablo_cmdq::{Irq, Masks, State, Timeouts, detail::Detail, dma::Yuv};

/// Immutable operation bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Queue, reset and frame completion deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    /// Standard operation bounds.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
    };
    /// Hardware interface selected by this driver.
    #[must_use]
    pub const fn queue(self) -> pablo_cmdq::Config {
        Compatible::V11.queue(self)
    }
}

/// Expected identity and event locations for an 11.0-compatible IP.
/// The register layout must be established independently of the
/// interrupt map. Use [Controller::new] for unmodified MCSC 11.0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Compatible {
    /// Expected IP_VERSION. Always checked before programming.
    pub version: u32,
    /// Layout of the separate interrupt banks.
    pub interrupts: events::Layout,
}
impl Compatible {
    /// Samsung MCSC 11.0.
    pub const V11: Self = Self {
        version: regs::VERSION,
        interrupts: events::Layout::V11,
    };
    /// Common command-engine settings with exact enable and error masks.
    #[must_use]
    pub const fn queue(self, cfg: Config) -> pablo_cmdq::Config {
        pablo_cmdq::Config {
            version: self.version,
            enabled: self.interrupts.enabled(),
            fatal: self.interrupts.fatal(),
            groups: pablo_cmdq::regs::ALL_GROUPS,
            max_frames: 8,
            addressing: Some(pablo_cmdq::wire::Addressing::Bits36),
            loader_gate: Some(regs::LOADER_RDMA),
            vertical_blank: true,
            auto_clock: true,
            timeouts: cfg.timeouts,
        }
    }
}
#[cfg(kani)]
mod proofs;
