//! # pure-qcom-iris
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
