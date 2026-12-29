//! # halos-qcom-eva
//!
//! Qualcomm EVA, the computer vision engine beside the video codec of canoe
//! (`qcom,canoe-cvp`): motion, depth, feature and warp functions behind one
//! firmware.
//!
//! ## Layers
//!
//! [`regs`] maps the core. [`Controller`] powers it, boots its firmware and
//! talks to it over the queues of [`vidc_hfi::queue`], which the video codec
//! uses too. [`packet`] holds the packets of this firmware. What a function
//! computes is between the client and the firmware: the driver passes the
//! payload on and describes the buffers in it.
//!
//! ## Who owns what
//!
//! | Item | Owner |
//! | --- | --- |
//! | Register mapping, message queues | [`Controller`], back with [`Controller::into_buffers`] |
//! | Clocks, power domains, cache slices, firmware image | Caller, behind [`Resources`] |
//! | Scratch and data memory of a session | [`Instance`], back with [`Instance::into_storage`] |
//! | A range between [`Controller::submit`] and its [`Reply`] | Engine |
//! | A range of a [`Kind::Persist`] packet | Engine until the session ends |
//! | Choice of clock level and bandwidth | Caller, with [`Controller::scale`] |
//!
//! ## Concurrency contract
//!
//! Serialize all calls on the controller. Only [`IrqHandle`] may run at the
//! same time, in the interrupt handler and while the core has power. Pass
//! its result to [`Controller::on_irq`], then call [`Controller::drain`]
//! until it returns `None`. Do not report the end of a wait as the end of
//! DMA: after a timeout or a cancelled call the engine still owns the
//! buffers until [`Controller::stop`] succeeds.
//!
//! ## Lifecycle
//!
//! | Stage | Rust | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | `msm_cvp_probe` |
//! | Boot | [`Controller::start`] | `iris_hfi_core_init` |
//! | Open | [`Controller::register`], [`Operation::Open`] | `msm_cvp_open`, `msm_cvp_session_create` |
//! | Work | [`Operation::Start`], [`Controller::submit`] | `msm_cvp_session_start`, `msm_cvp_session_process_hfi` |
//! | Close | [`Operation::Stop`], [`Operation::Close`] | `msm_cvp_session_stop`, `msm_cvp_session_deinit` |
//! | Sleep | [`Controller::suspend`], [`Controller::resume`] | `__power_collapse`, `__resume` |
//! | Shutdown | [`Controller::stop`] | `iris_hfi_core_release` |
//!
//! ## Wiring it into a kernel
//!
//! 1. Map the registers and allocate [`SHARED`] bytes of coherent memory,
//!    aligned to 1 MiB and visible at a 32-bit address.
//! 2. Implement [`Resources`] with the clocks, domains, votes and the secure
//!    firmware loader. The provider checks the image. The driver never sees
//!    it.
//! 3. Create the controller with [`Config::canoe_v2`] and call
//!    [`Controller::start`].
//! 4. For each client build an [`Instance`], register it and execute
//!    [`Operation::Open`].
//! 5. Send the configuration packets, execute [`Operation::Start`] and submit
//!    frames. Collect the replies with [`Controller::wait_next`].
//! 6. Execute [`Operation::Stop`] and [`Operation::Close`], then unregister.
//!    Call [`Controller::stop`] before the shared memory goes away.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-eva";
mod boot;
mod ctrl;
pub mod error;
mod irq;
pub mod packet;
mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod reply;
mod session;
pub mod transport;

pub use ctrl::{Config, Controller, Released, Slice, SliceUser, State, Timeouts, Ubwc};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Irq, IrqHandle};
pub use packet::{Feature, Job, Kind, Reply};
pub use power::*;
pub use regs::Sources;
pub use reply::Event;
pub use session::{Access, Buffer, Id, Instance, Operation, Phase, Request, Setup, Storage};
pub use transport::{Buffers, SCRATCH_WORDS, SHARED};
pub use video::Span;
