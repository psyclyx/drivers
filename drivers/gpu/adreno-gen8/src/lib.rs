//! Qualcomm Adreno 840 (gen8.2.1), an a8xx GPU behind a GMU.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "adreno-gen8";

pub mod chip;
mod config;
mod ctrl;
mod error;
pub mod fault;
pub mod fw;
mod gmu;
pub mod hfi;
pub mod irq;
pub mod pm4;
mod queue;
pub mod regs;
pub mod rpmh;
mod sqe;
pub mod watchdog;

pub use chip::{Chip, Memory, Ubwc};
pub use config::{Config, Features, Timeouts};
pub use ctrl::{
    Controller, CorePower, LIMITS_ALWAYS, LIMITS_BATTERY, LIMITS_CURRENT, LIMITS_TEMPERATURE,
    Level, Platform, Refused, SecureExit, StallsTerminated, State, Windows, ZAP_PAS,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use fault::{Capture, SmmuFault};
pub use gmu::{Gmu, GmuPages, LOG_BYTES, Mapping};
pub use irq::{Action, GmuIrq, Irq, IrqHandle, Taken};
pub use queue::{
    Completion, Doorbell, Global, Outcome, PAGE, Pages, Queue, RING_WORDS, SPAN, Stream, Submitted,
    Table, words,
};
pub use sqe::Microcode;
pub use watchdog::{Patience, Verdict, Watchdog};
