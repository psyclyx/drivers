//! # halos-google-eh
//!
//! Emerald Hill hardware compression and decompression of 4 KiB pages.
//!
//! ## Layers
//!
//! [`wire`] defines type-zero descriptors, physical block addresses and
//! command words. [`queue`] owns the colored FIFO and its destination
//! pool. [`command`] manages independent decompression banks.
//! [`ctrl`] coordinates reset, interrupts, submission and teardown.
//!
//! ## Who owns what
//!
//! The caller provides exclusive DMA mappings, platform clocks and power,
//! a working IOMMU or S2MPU domain, payload [`hw::Segment`]s and any
//! software backlog. The driver owns the descriptor ring, compressed
//! outputs, staging area and optional result writeback until returned
//! through [`Controller::into_buffers`].
//!
//! ## Concurrency contract
//!
//! One worker owns the controller. It may have multiple compression
//! and decompression requests in flight. Lend a cloned [`IrqHandle`] to
//! the error handler. Pass the snapshot to the worker. Keep pages mapped,
//! synchronized and untouched until the ticket or command is retired.
//! Never reuse a timed-out transfer until it completes or reset succeeds.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [Controller::new] | eh_init_compression, eh_init_decompression |
//! | handoff | [Controller::start] | eh_hw_init |
//! | reset | [Controller::recover] | eh_reset |
//! | configure | [Controller::start] | eh_compr_fifo_init |
//! | run | [Controller::submit], [Controller::poll] | eh_compress_page, eh_process_completed_descriptor |
//! | run | [Controller::decompress], [Controller::wait_command] | eh_setup_dcmd, eh_decompress_page |
//! | suspend | [Controller::suspend] | eh_suspend |
//! | resume | [Controller::resume] | eh_resume |
//! | stop | [Controller::stop] | eh_hw_deinit |
//!
//! ## Wiring it into a kernel
//!
//! Map a 4 KiB register range with native 64-bit accesses. Drain output
//! in FIFO order. Use one command slot per outstanding decompression.
//! Payload mappings must not alias each other or the driver's buffers.
//! For platforms without global reset, quiesce the domain externally
//! before recovering from an outstanding, stuck decompression.
#![no_std]
#![forbid(unsafe_code)]
pub mod command;
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
pub mod wire;
pub use command::{Command, Source};
pub use ctrl::{Buffers, Config, Controller, Detected, Quirks, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use queue::{Completion, Cursor, Queue, Ticket};
pub use wire::{DESCRIPTOR, Layout, Outcome, PAGE};
/// Diagnostic name.
pub const DEVICE: &str = "google-eh";
