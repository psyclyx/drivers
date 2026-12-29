//! # halos-q6voice
//!
//! Qualcomm ADSP Common Voice Driver (CVD) client.
//! Linux sequencing follows `techpack/audio/dsp/q6voice.c` and
//! `techpack/audio/asoc/msm-pcm-host-voice-v2.c`.
//!
//! ## Layers
//!
//! [`q6::voice`] encodes MVM, CVS and CVP payloads. [`apr`] provides
//! framing. [`Controller`] holds a single application session across APR
//! transport leases. [`Client`] pairs it with a packet endpoint and an
//! event handler. A session can share the link with audio and other
//! voice sessions through distinct APR port routes.
//!
//! ## Who owns what
//!
//! The caller chooses the host port, passive or full control names,
//! endpoint configuration, DSP revision, buffer capacities and any
//! firmware calibration. Keep the transport open and all shared memory
//! pinned from the first submission through a clean stop or remote reset.
//! Each [`Window`] owns one independent whole-page allocation. The
//! single descriptor allocation is reused after each map response.
//!
//! ## Concurrency contract
//!
//! Serialize access to a controller. At most one ordinary command may
//! be outstanding. Every poll dispatches unsolicited events immediately.
//! The handler must finish consuming borrowed in-band bytes before
//! returning. DMA notifications also update the retained buffer state.
//! One-way frame replies can be sent while another command is pending.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | voice_apr_register |
//! | Probe | [`Client::start`] | voice_get_cvd_version |
//! | Configure | [`Client::open`], [`Client::graph`] | voice_create_mvm_cvs_session, voice_setup_vocproc |
//! | Start | [`Client::run`] | voc_start_voice_call |
//! | Transfer | [`Client::step`], [`Client::decode`], [`Client::push`] | qdsp_cvs_callback, qdsp_cvp_callback |
//! | Stop | [`Client::stop`] | voc_end_voice_call |
//! | Recover | [`Controller::after_reset`] | RESET_EVENTS |
//!
//! ## Wiring it into a kernel
//!
//! Bring up AFE, clocks and the physical codec separately. Select
//! the CVP API from AVCS. Enable passive sessions through the modem
//! call service or run an application vocoder in full control. Drive
//! [`Client::try_submit`] with [`Client::step`] from a scheduler or
//! use the bounded async helpers. Resume a published command via
//! [`Client::finish`] after timeout or cancellation. On link loss
//! quiesce the DSP and discard stale packets before recovery.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "q6voice";
mod client;
mod control;
mod data;
pub mod error;
mod memory;
#[cfg(kani)]
mod proofs;
mod session;
mod setup;
pub use client::{Client, Completion, Step};
pub use control::{Controller, Session, State};
pub use data::{Capture, Play};
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{
    Bound,
    time::{ms, us},
};
pub use memory::{Role, Window};
use q6::voice;
pub use setup::{Graph, Options};
/// Control deadlines and polling policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Packet submission.
    pub space: Bound,
    /// CVD command completion.
    pub reply: Bound,
}

impl Timeouts {
    /// TIMEOUT_MS in q6voice.c is one second. Use 100 µs polls.
    pub const LINUX: Self = Self {
        space: Bound::new(ms(1000), us(100)),
        reply: Bound::new(ms(1000), us(100)),
    };
}
/// APR endpoint configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Time limits and pacing.
    pub timeouts: Timeouts,
    /// Maximum messages consumed before sleeping.
    pub batch: u16,
    /// Known CVD ABI or None to query MVM.
    pub version: Option<voice::Version>,
    /// Accept a legacy peer that explicitly rejects the version query.
    pub fallback: bool,
    /// CVP API level from AVCS service information.
    pub cvp_api: u32,
    /// Module parameter layout.
    pub layout: q6::Layout,
}

impl Config {
    /// Conservative CVP defaults. Probe CVD and permit legacy versions.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        batch: 32,
        version: None,
        fallback: true,
        cvp_api: 0,
        layout: q6::Layout::Legacy,
    };
}
