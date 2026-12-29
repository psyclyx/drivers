//! # halos-qcom-iris
//!
//! Qualcomm Iris video codec of the fourth VPU generation, as in canoe v2:
//! H.264, HEVC, VP9 and AV1 decode, H.264 and HEVC encode.
//!
//! ## Layers
//!
//! [`regs`] maps the core. [`Controller`] powers it, boots its firmware and
//! talks to it over the queues of [`transport`]. The messages come from
//! [`vidc_hfi::gen2`], the frame queues from [`video`]. A [`Setup`] and
//! [`sizes`] tell how much work memory a session needs.
//!
//! ## Who owns what
//!
//! | Item | Owner |
//! | --- | --- |
//! | Register mapping, message queues | [`Controller`], back with [`Controller::into_buffers`] |
//! | Clocks, power domains, resets, cache slices, firmware image | Caller, behind [`Resources`] |
//! | Work memory, stream and picture buffers | [`Instance`], back with [`Instance::into_storage`] |
//! | A buffer between queueing and its [`Done`] | Firmware |
//! | A picture with [`Done::retained`] | Client for reading, firmware as a reference |
//! | Choice of clock level and bandwidth | Caller, with [`Controller::scale`] |
//!
//! ## Concurrency contract
//!
//! Serialize all calls on the controller. Only [`IrqHandle`] may run at the
//! same time, in the interrupt handler and while the core has power. Pass
//! its result to [`Controller::on_irq`], then call [`Controller::drain`]
//! until it returns `None`. Do not report the end of a wait as the end of
//! DMA: after a timeout or a cancelled call the firmware still owns the
//! buffers until [`Controller::stop`] succeeds.
//!
//! ## Lifecycle
//!
//! | Stage | Rust | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | `msm_vidc_probe` |
//! | Boot | [`Controller::start`] | `msm_vidc_core_init`, `__power_on_iris4` |
//! | Open | [`Controller::register`], [`Operation::Open`] | `msm_vidc_open`, `venus_hfi_session_open` |
//! | Stream | [`Operation::Start`], [`Controller::queue_input`], [`Controller::queue_output`] | `msm_vidc_start_streaming`, `venus_hfi_queue_buffer` |
//! | New settings | [`Event::Settings`], [`End::Settings`], [`Operation::Resume`] | `msm_vidc_state_change_input_psc`, `msm_vidc_process_resume` |
//! | Drain | [`Operation::Drain`], [`End::Drain`] | `msm_vidc_process_drain` |
//! | Sleep | [`Controller::suspend`], [`Controller::resume`] | `venus_hfi_suspend`, `__resume` |
//! | Shut down | [`Controller::stop`] | `msm_vidc_core_deinit` |
//!
//! ## Wiring it into a kernel
//!
//! 1. Implement [`Resources`] on the clock, reset, power domain,
//!    interconnect, cache and secure firmware services.
//! 2. Map [`SHARED`] bytes and lend [`SCRATCH_WORDS`] words, then call
//!    [`Controller::new`] and [`Controller::start`].
//! 3. Take the work memory size from [`Setup::plan`], build an
//!    [`Instance`], register it and execute [`Operation::Open`].
//! 4. Decode: start the input and queue a stream header. After
//!    [`Event::Settings`] reserve pictures of the reported [`Format`] and
//!    start the output. Encode: start both sides in any order.
//! 5. Reserve and fill buffers through [`Controller::session`], queue them
//!    and release them after their [`Done`]. Bring a reference back with
//!    [`Controller::recycle`] or end it with [`Controller::retire`].
//! 6. Stop both sides, execute [`Operation::Close`] and unregister. Call
//!    [`Controller::stop`] before the shared memory goes away.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-iris";
mod boot;
mod ctrl;
pub mod error;
mod irq;
mod params;
mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod reply;
mod session;
pub mod sizes;
mod stream;
pub mod transport;

pub use ctrl::{Config, Controller, Released, Slice, SliceKind, State, Timeouts, Ubwc};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Irq, IrqHandle};
pub use params::{Color, Decoder, Encoder, Header, Part, Pixel, Plan, Quantizers, Setup};
pub use power::*;
pub use regs::Sources;
pub use reply::{Done, End, Event, Picture, Report};
pub(crate) use session::Pending;
pub use session::{Format, Id, Instance, Operation, Phase, SessionView, Storage};
pub use stream::Control;
pub use transport::{Buffers, SCRATCH_WORDS, SHARED, Window, WindowKind};
pub use vidc_hfi::gen2::{RateControl, Sequence};
pub use video::{
    Client, Codec, Crop, Direction, Mode, Ownership, Port, Rate, Session, Size, Span, Tag, Ticket,
};
