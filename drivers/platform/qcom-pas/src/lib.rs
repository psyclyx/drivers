//! # halos-qcom-pas
//!
//! Peripheral Authentication Service boot, handover and shutdown for
//! Qualcomm peripheral firmware and remote processors. Linux references
//! are drivers/soc/qcom/{peripheral-loader,subsys-pil-tz}.c and
//! drivers/remoteproc/qcom_q6v5_pas.c.
//!
//! ## Layers
//!
//! [`Buffers`] validates physical ranges and publishes MDT data. [`power`]
//! implements regulator and clock votes. [`Controller`] sequences the
//! secure monitor, ownership transfers, IRQs and stop requests. [`Paired`]
//! adds the separate device tree image of newer processors, [`canoe`]
//! lists those of the SM8850 and [`spss`] signals with the secure one.
//!
//! ## Who owns what
//!
//! The caller chooses the PAS identifier, VM, resources, physical memory
//! and firmware. The controller retains the image and all scratch storage
//! until secure shutdown and VM release. The monitor alone authenticates
//! and starts the image. No boot address is programmed directly.
//!
//! ## Concurrency contract
//!
//! Serialize control operations and keep the same providers attached.
//! Route hardware and SMP2P events through [`Sideband`]. Stop downstream
//! DMA clients and communication services before shutdown. After cancellation
//! retry [`Controller::shutdown`] with [`Stop::Immediate`]. Resolve a lost
//! secure reply before retrying, without freeing any buffers.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | pil_desc_init |
//! | Discover | [`Controller::supported`] | qcom_scm_pas_supported |
//! | Record | [`Controller::publish_record`] | pil_setup_region |
//! | Boot | [`Controller::boot`] | pil_boot, subsys_powerup |
//! | Boot with device tree | [`Paired::boot`] | adsp_load, adsp_start |
//! | Take over | [`Controller::attach`], [`Paired::attach`] | adsp_attach, spss_attach |
//! | Monitor | [`Controller::poll`] | proxy_unvote_intr_handler, subsys_wdog_bite_irq_handler |
//! | Stop | [`Controller::shutdown`] | subsys_shutdown, pil_shutdown |
//! | Retire | [`Controller::clear_record`] | pil_release_mmap |
//! | Release | [`Controller::into_buffers`] | pil_desc_release |
//!
//! ## Wiring it into a kernel
//!
//! Use physical addresses visible to the secure monitor. The metadata
//! buffer must be contiguous, page-aligned and uncached. Build an
//! [`mdt::Plan`] using the appropriate relocation rule. Use
//! [`Config::processor`] with a live SMP2P adapter and any independent
//! watchdog IRQs. For peripherals without processor IRQs use
//! [`Config::firmware`]. Revoke stale notifications before a new boot.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pas";
#[cfg(kani)]
mod proofs;

pub mod canoe;
mod control;
pub mod error;
mod image;
pub mod imem;
mod paired;
pub mod power;
mod signal;
pub mod spss;
pub use canoe::Subsystem;
pub use control::{Controller, Operation, Outcome, State, Stop};
use core::time::Duration;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Bound, time::ms};
pub use image::Buffers;
pub use paired::Paired;
pub use power::{Power, Vote};
use scm::service::Pas;
pub use signal::{Lines, Sideband, Signals, Smp2p};
pub use spss::Spss;
/// When to release the temporary startup vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Handover {
    /// At remote readiness or immediately after authentication without a ready IRQ.
    Ready,
    /// On the proxy unvote interrupt.
    Interrupt,
    /// On interrupt or after the configured interval.
    Timeout,
}

/// Control wait budgets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Remote error-service readiness.
    pub ready: Bound,
    /// Acknowledgment of the force-stop indication.
    pub stop: Bound,
    /// Proxy vote expiry when using timeout handover.
    pub proxy: Duration,
}

impl Timeouts {
    /// Linux ERR_READY, STOP_ACK_TIMEOUT_MS and PROXY_TIMEOUT_MS.
    pub const LINUX: Self = Self {
        ready: Bound::new(ms(10_000), ms(1)),
        stop: Bound::new(ms(1000), ms(1)),
        proxy: ms(10_000),
    };
}
/// Memory setup policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setup {
    /// Issue PAS_MEM_SETUP for both fixed and relocated images, as in pil_boot.
    Always,
    /// Issue PAS_MEM_SETUP for relocated images, as in qcom_mdt_load.
    Relocated,
}

/// Secure processor wiring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Secure monitor peripheral ID.
    pub pas: Pas,
    /// Optional VM to receive the image after host staging.
    pub vm: Option<u8>,
    /// Memory setup rule.
    pub setup: Setup,
    /// Extra bytes at the end of the PAS memory window.
    pub tail: u64,
    /// Wait for the remote ready event.
    pub ready: bool,
    /// Signal force-stop before a graceful shutdown.
    pub stop: bool,
    /// Proxy release policy.
    pub handover: Handover,
    /// Control deadlines.
    pub timeouts: Timeouts,
    /// Repeat a refused secure shutdown, for a modem that is still
    /// encrypting its memory.
    pub decrypt: Option<Bound>,
    /// Ping the processor when attaching to it and wait this long.
    pub pong: Option<Bound>,
}

impl Config {
    /// Peripheral firmware with no sideband IRQs.
    pub const fn firmware(pas: Pas) -> Self {
        Self {
            pas,
            vm: None,
            setup: Setup::Always,
            tail: 0,
            ready: false,
            stop: false,
            handover: Handover::Ready,
            timeouts: Timeouts::LINUX,
            decrypt: None,
            pong: None,
        }
    }
    /// Processor with ready, proxy-unvote and force-stop signaling.
    pub const fn processor(pas: Pas) -> Self {
        Self {
            ready: true,
            stop: true,
            handover: Handover::Interrupt,
            ..Self::firmware(pas)
        }
    }
}
/// Platform objects lent to one operation. All three must refer to the
/// same subsystem for the full controller lifetime.
pub struct Ports<'a, S: ?Sized, P: ?Sized, L: ?Sized> {
    /// Serialized secure monitor.
    pub secure: &'a mut S,
    /// Power votes.
    pub power: &'a mut P,
    /// IRQ and force-stop sideband.
    pub sideband: &'a mut L,
}
