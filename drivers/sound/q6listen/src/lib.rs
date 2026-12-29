//! # halos-q6listen
//!
//! Qualcomm Listen Stream Manager (LSM) sessions over APR. Covers voice
//! wakeup, graph-based detection, staged models, detection notifications
//! and DMA look-ahead capture. Linux references are q6lsm.c and
//! msm-lsm-client.c in techpack/audio.
//!
//! ## Layers
//!
//! `q6::lsm` encodes the payloads. This driver binds them to the LSM
//! service, tracks resources through acknowledgement, and returns audio
//! through explicit read tickets. The transport implements [`ipc::Packet`].
//!
//! ## Who owns what
//!
//! The controller borrows one APR packet scratch area, caller-provided
//! read slots and page-aligned DMA windows. Keep allocations pinned
//! until their windows are local again. The caller selects topologies,
//! model content and detection policy, and routes microphone audio to the
//! selected AFE or ADM port.
//!
//! ## Concurrency contract
//!
//! One mutable owner for all eight sessions. Serialize control commands.
//! Read completion, rejection and detection notifications can interleave
//! with each other and with the pending command. The event callback must
//! consume or copy borrowed bytes before it returns. A dropped future can
//! leave a published command. Check [`Controller::pending`] and resume with
//! [`Client::finish`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attached | [`Controller::new`] | q6lsm_client_alloc |
//! | Running | [`Controller::start`], [`Client::execute`], [`Client::try_read`] | q6lsm_open, q6lsm_start, q6lsm_read |
//! | Stopped | [`Client::shutdown`], [`Controller::stop`] | q6lsm_stop, q6lsm_close, q6lsm_client_free |
//! | Failed | [`Controller::after_reset`] | RESET_EVENTS |
//!
//! ## Wiring it into a kernel
//!
//! Bind the whole APR LSM service, including port zero for mapping
//! replies. Set the LSM API revision from AVCS firmware discovery and
//! select the firmware's module instance policy. Obtain microphone
//! clocks and routes before starting detection. Drive [`Client::step`]
//! from the serialized receive worker even outside control calls. Assert
//! a remote reset and drain old traffic before returning uncertain DMA
//! loans through [`Controller::after_reset`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "q6listen";
mod capture;
mod client;
mod command;
mod control;
pub mod error;
mod memory;
#[cfg(kani)]
mod proofs;
mod setup;
pub use capture::{Read, Slot, Ticket};
pub use client::{Client, Completion, Event, Step};
pub use command::Command;
pub use control::{Controller, State, Stream};
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{
    Bound,
    time::{ms, us},
};
pub use memory::{Block, Model, Role, Window};
pub use q6::lsm::Session;
pub use setup::{Input, Lab, Module};
/// APR command deadlines and pacing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Packet submission.
    pub space: Bound,
    /// Control reply.
    pub reply: Bound,
    /// Look-ahead completion.
    pub capture: Bound,
}

impl Timeouts {
    /// Linux q6lsm.c APR_TIMEOUT and msm-lsm-client.c period timeout.
    pub const LINUX: Self = Self {
        space: Bound::new(ms(1000), us(100)),
        reply: Bound::new(ms(1000), us(100)),
        capture: Bound::new(ms(2000), us(100)),
    };
}
/// Listen service configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Control and capture deadlines.
    pub timeouts: Timeouts,
    /// Maximum packets to drain per wait poll.
    pub batch: u16,
    /// AVCS LSM API version, zero when unknown.
    pub api: u32,
    /// AVS instance ID support.
    pub layout: q6::Layout,
    /// Look-ahead DMA alignment in bytes, at least the platform cache line on noncoherent systems.
    pub quantum: u32,
}

impl Config {
    /// Conservative legacy defaults. The DSP requires at least 32-byte
    /// alignment. Increase `quantum` if necessary for cache maintenance.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        batch: 16,
        api: 0,
        layout: q6::Layout::Legacy,
        quantum: 32,
    };
    /// Select a parameter layout. Commands for the original wakeup
    /// engine and LAB enable use the short header on legacy firmware.
    pub const fn parameters(self, legacy: bool) -> q6::lsm::Layout {
        match self.layout {
            q6::Layout::Instances => q6::lsm::Layout::V3,
            q6::Layout::Legacy if legacy => q6::lsm::Layout::V1,
            q6::Layout::Legacy => q6::lsm::Layout::V2,
        }
    }
}
