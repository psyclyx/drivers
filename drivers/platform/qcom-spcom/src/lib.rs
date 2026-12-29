//! # halos-qcom-spcom
//!
//! Messages to the applications of the Qualcomm Secure Processor.
//!
//! ## Layers
//!
//! [`wire`] is the frame of a message. [`Channel`] matches requests with
//! responses on one channel, as client or as server. [`Measurements`] is the
//! table behind the firmware image that carries its measurements across a
//! restart, and [`utils`] chooses the image and reads the debug words.
//!
//! ## Who owns what
//!
//! The caller binds one GLINK channel per [`Channel`], loads the firmware and
//! decides who may talk to which application. A buffer whose address went
//! out in a message belongs to the application until its protocol, or a
//! restart of the processor, says otherwise.
//!
//! ## Concurrency contract
//!
//! One owner per channel, with one exchange at a time. A cancelled request
//! can be followed by another one, since late responses carry an old number.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Channel::new`] | spcom_init_channel |
//! | Handoff | [`Channel::open`] | spcom_rpdev_probe |
//! | Run | [`Channel::request`], [`Channel::next`], [`Channel::respond`] | spcom_send_message, spcom_rx |
//! | Stop | [`Channel::close`] | spcom_rpdev_remove |
//!
//! ## Wiring it into a kernel
//!
//! The processor is the GLINK edge `spss`. Channels `sp_kernel` and `sp_ssr`
//! always exist, the others appear with their applications. Keep the system
//! awake for up to [`wire::HOLD`] after a message, until it was handled.
//! Close every channel when the edge goes down, before the memory of the
//! edge goes away. `qcom-pas` starts the processor.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-spcom";
mod channel;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod utils;
pub mod wire;
pub use channel::{Channel, Role, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use utils::{Image, Measurements};
pub use wire::Buffer;
