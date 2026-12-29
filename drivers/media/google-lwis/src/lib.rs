//! # halos-google-lwis
//!
//! Google LWIS register I/O, DMA-buffer access and interrupt routing.
//!
//! ## Layers
//!
//! [`regs`] checks dynamic block and subword addressing. [`wire`] defines
//! trusted kernel I/O entries and result shapes. [`buffer`] isolates
//! CPU and device ownership. [`irq`] handles regular, aggregate, leaf
//! and GPIO events. [`zuma`] describes hardware event codes and banks.
//! [`zuma::capture`] and [`zuma::processing`] manage DMA ownership
//! and frame retirement on dedicated CSI and ISP contexts.
//! [`zuma::capture::Raw10`] drives the native image WDMA registers.
//! [`zuma::capture::Stream`] alternates two mappings on a live link.
//! [`ctrl`] owns mappings and lifecycle. [`io`] drives
//! validated programs. The [`lwis`] subsystem owns event delivery and
//! transaction scheduling. [`platform`] manages shared power,
//! performance votes, direct clock settings and cache clients.
//!
//! ## Who owns what
//!
//! A [`Controller`] owns the register windows of one LWIS device and
//! borrows the immutable bank layout and a word of mutable subscription
//! state per bank. Callers own all programs, result buffers and mapped
//! [`Buffer`]s. The integration layer supplies concrete power, clock,
//! PHY, cache and IOMMU providers.
//!
//! ## Concurrency contract
//!
//! Serialize votes, mask updates and programs on the owner. A separate
//! [`IrqHandle`] can snapshot and clear a root and its leaves without
//! sleeping. Drain handlers before changing subscriptions or stopping.
//! Threaded programs may sleep. [`Controller::execute_now`] accepts only
//! bounded synchronous entries.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | lwis_ioreg_get |
//! | Enable | [`Controller::start`] | lwis_device_enable |
//! | Subscribe | [`Controller::source`] | lwis_interrupt_event_enable |
//! | Execute | [`Controller::execute`] | process_transaction |
//! | RAW10 | [`zuma::capture::Capture::submit_raw10`] | ispfe_loch_up, ispfe_arm |
//! | Rearm RAW10 | [`zuma::capture::Stream::on_irq`] | ispfe_ch_irq, ispfe_arm_next |
//! | Receive | [`Controller::on_irq`] | interrupt_emit_events |
//! | Release | [`Controller::stop`] | lwis_device_disable |
//!
//! ## Wiring it into a kernel
//!
//! Supply authorized mappings, their actual native widths and lengths,
//! and the documented event layout. Use [`lwis::Broker`] to join client
//! votes and [`lwis::Scheduler`] to dispatch work. These entries are
//! trusted device programs. Validate user policy before constructing
//! them, including every address written to hardware.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "google-lwis";
pub mod buffer;
pub mod ctrl;
pub mod error;
pub mod io;
pub mod irq;
pub mod platform;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub mod zuma;
pub use buffer::{Buffer, Direction, Span};
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use hw::regmap::Width;
pub use irq::{Bank, Events, IrqHandle, Kind, Mapping, Notice, Registers, Route, Snapshot};
pub use regs::{Block, Guard, Register};
pub use wire::{Check, Entry, Need, Progress, Read, Response};
