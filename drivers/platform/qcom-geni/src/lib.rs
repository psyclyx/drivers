//! # halos-qcom-geni
//!
//! QUPv3 serial engines on SM4350 (Holi). The firmware already in each
//! engine selects SPI, UART or I²C. This driver checks that choice before
//! changing pins or clocks.
//!
//! ## Layers
//!
//! [`regs`] describes the shared SE window. [`wire`] owns clock,
//! packing and command fields. [`ctrl`] owns handoff and teardown.
//! [`io`] drives both serial buses and the UART FIFOs. [`transfer`] binds
//! DMA payloads to either the built-in engine in [`direct`] or an
//! external channel pair via [`gsi`]. [`uart`] adapts a running port to
//! serial clients and retunes its line clock.
//!
//! ## Who owns what
//!
//! One [`Controller`], [`DmaController`] or [`uart::DmaPort`] per engine.
//! The caller owns QUP AHB and source clocks, pin mux, and any
//! platform arbitration. A shared [`Gsi`] uses firmware locks around
//! each bus transaction.
//!
//! ## Concurrency contract
//!
//! A bus message borrows its engine exclusively. Bus commands are polled,
//! with interrupts masked at the top level. The optional UART interrupt
//! FIFO handler owns an [`IrqHandle`] and returns a snapshot to the owner.
//! The high-speed handler schedules [`uart::DmaPort::service`] on that
//! port's serialized worker, which owns all four IRQ status words.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | `get_se_proto`, `get_tx_fifo_depth` |
//! | handoff / reset | `stop` | `geni_cancel_m_cmd`, `geni_abort_m_cmd` |
//! | configure / start | `start` | `geni_se_init`, `geni_se_select_mode` |
//! | serial DMA | [`uart::DmaPort::start`], [`uart::DmaPort::service`] | start_rx_sequencer, handle_rx_dma_xfer |
//! | stop / recover | `stop`, then `start` | cancel, abort, force default |
//!
//! ## Wiring it into a kernel
//!
//! Map the child's `se_phys` window, enable its clocks and select active
//! pins. Attach with the matching [`Protocol`] and the actual parent clock.
//! Start before handing the engine to an `i2c::Client` or `spi::Client`,
//! or feed the UART with `put` and drain it with `read_uart`. Stop before
//! gating the clocks. After a cancelled future, stop before reuse.
//! Use [`DmaController`] with [`SeDma`] for integrated DMA or [`Gsi`]
//! with a [`dma::gpi::Engine`] for firmware without CPU FIFOs.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic source.
pub const DEVICE: &str = "qcom-geni";
pub mod ctrl;
pub mod direct;
pub mod gsi;
pub mod transfer;
pub use direct::SeDma;
pub use gsi::Gsi;
pub use transfer::{DmaController, Payloads};
pub mod error;
pub mod io;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod uart;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Protocol, State, Timeouts, Wrapper};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use io::{Irq, IrqHandle};
