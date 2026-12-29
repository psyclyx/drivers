//! # halos-cirrus-dsp
//!
//! Shared HALO memory and control protocol for Cirrus amplifiers.
//!
//! ## Layers
//!
//! [`wire`] validates borrowed WMFW v3 and WMDR v1 images. [`memory`]
//! constrains the address calculations to each part's actual RAM.
//! [`loader`] writes the image through [`Transport`], discovers the
//! DSP's algorithm table, then resolves controls and tuning blocks.
//!
//! ## Who owns what
//!
//! Drivers supply the physical transport and own power, reset, DSP
//! run state, clocks, faults and mailbox protocol. The host supplies
//! trusted firmware and the algorithm table's backing slice. An
//! immutable [`Directory`] borrows that slice for a single boot.
//!
//! ## Concurrency contract
//!
//! Halt the DSP before loading firmware or coefficients. Keep the
//! register interface exclusive throughout a load. On error or
//! cancellation reset the DSP before attempting another load.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Firmware::parse`, `Coefficients::parse` | cl_dsp_header_parse |
//! | reset | driver | halt core |
//! | configure | `download`, `discover`, `Directory::apply` | wm_adsp_load, wm_halo_setup_algs, wm_adsp_load_coeff |
//! | run | `Directory::symbol` | cl_dsp_get_reg |
//! | stop / recover | driver | discard directory on DSP reset |
//!
//! ## Wiring it into a kernel
//!
//! Supply a [`Transport`] bound to the selected bus and chip. Raw
//! transfers carry complete 32-bit words, in big-endian wire order.
//! Adapt [`Error`] through [`Transport::image_error`] to keep the
//! concrete bus and driver fault classes intact.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "cirrus-dsp";
pub mod loader;
pub mod memory;
#[cfg(kani)]
mod proofs;
pub mod transport;
pub mod wire;
pub use loader::{Directory, Symbol, discover, download};
pub use memory::{Algorithm, Layout};
pub use transport::{Register, Transport};
pub use wire::{Coefficients, Control, Error, Firmware, Result, Space};
