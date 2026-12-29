//! # halos-exynos-usi
//!
//! Samsung USIv2 on Google's Zuma Pro. The controller behind a USI port
//! changes with the SYSREG selection. Only use the selected register map.
//!
//! ## Layers
//!
//! [`regs`] has separate UART, HSI2C and SPI maps of the same window,
//! [`wire`] the clock calculations, [`ctrl`] reset and configuration,
//! [`io`] FIFO service and [`uart`] the serial port adapter.
//! [`transfer`] adds paired external DMA to the SPI controller.
//! [`spi::Words`] supports 16- and 32-bit SPI shifts and FIFO byte swapping.
//!
//! ## Who owns what
//!
//! The caller owns the power and clock domains and pin groups. Each
//! [`Controller`] owns one port and one protocol for its lifetime.
//!
//! ## Concurrency contract
//!
//! SPI and I²C are polled with exclusive access. Keep the I²C interrupt
//! masked at the GIC during polling. Only the UART exports a cloneable
//! interrupt handle. It never touches a FIFO.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | parse firmware properties |
//! | handoff | `select` | `regmap_update_bits` on USI_SW_CONF |
//! | reset / configure / start | `start` | `exynos_usi_init`, controller setup |
//! | DMA | [`DmaController`], [`spi::Words`] | `prepare_dma`, `enable_datapath`, `wait_for_xfer` |
//! | stop | `stop` | quiesce pins, mask, reset |
//! | recover | `start` | reset after timeout or cancelled future |
//!
//! ## Wiring it into a kernel
//!
//! Set ipclk, enable the gate and mux pins. With the port quiescent, call
//! [`Controller::select`] on the SYSREG word from `samsung,usi-offset` if
//! present, then [`Controller::start`]. The dedicated debug console has
//! no SYSREG selection. On touch SPI first acquire the bus from the AoC.
//! For SPI DMA, reserve TX and RX channels before binding [`DmaController`].
//! Drive completion through this owner exclusively. Call [`DmaController::stop`]
//! after cancellation, before releasing either channel or its mappings.
//! Flush UART before stopping if output matters.
#![no_std]
#![forbid(unsafe_code)]
/// Device name for diagnostics.
pub const DEVICE: &str = "exynos-usi";
pub mod ctrl;
pub mod error;
pub mod io;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod secondary;
pub mod transfer;
pub mod uart;
pub mod wire;
pub use ctrl::{Config, Controller, Protocol, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use io::{Irq, IrqHandle, RxByte};

pub use transfer::{DmaConfig, DmaController};
