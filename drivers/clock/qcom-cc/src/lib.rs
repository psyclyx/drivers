//! # halos-qcom-cc
//!
//! Qualcomm Holi GCC, DISPCC and GPUCC clock and reset providers.
//!
//! ## Layers
//!
//! [`gcc`], [`dispcc`] and [`gpucc`] are hardware descriptions. [`tree`] describes
//! the binding space. [`wire`] handles divider, PLL and MND arithmetic.
//! [`Controller`] applies [`clock::Demand`]s with ordered regulator votes.
//! [meter] independently measures physical clock rates.
//!
//! ## Who owns what
//!
//! Each block owns its registers and tracks requested leaf clocks.
//! Share each binding through [`clock::Manager`]. The caller supplies
//! external source rates, independent regulator slots for CX and MX
//! (and GX for the graphics controller),
//! domain access and any clocks required to keep regulator communication
//! alive. Power domains have their own owners.
//!
//! ## Concurrency contract
//!
//! Serialize register and supply changes through one controller per
//! aperture. Hold external sources while muxed in. After an interrupted
//! transition recover the supply provider before calling `restore`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qcom_cc_map |
//! | configure | `start` | gcc_holi_probe, disp_cc_holi_probe, gpu_cc_holi_probe |
//! | run | `set`, `apply` | clk_rcg2_ops, clk_branch2_ops |
//! | handoff | `sync` | qcom_cc_sync_state |
//! | reset | `pulse`, `reset` | qcom_reset, qcom_reset_set_assert |
//! | recover | `restore` | finish a reset and replay clock votes |
//! | stop | `stop` | drop ordinary consumers |
//!
//! ## Wiring it into a kernel
//!
//! Bring up the regulator transport and parent domains first. Supply
//! [`Rails`], [`GpuRails`] or an equivalent [`Power`] implementation. Attach each
//! controller with its own mapping and [`Block`]. Install required votes
//! before releasing boot clocks. Use [`regulator::FixedLevel`] only for
//! performance levels actually guaranteed by the platform.
#![no_std]
#![forbid(unsafe_code)]
pub mod canoe;
pub mod ctrl;
pub mod dispcc;
pub mod error;
pub mod gcc;
pub mod gpucc;
mod hardware;
pub mod meter;
mod plan;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod supply;
mod transition;
pub mod tree;
pub mod wire;
pub use ctrl::{Config, Controller, Edit, Retention, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use hardware::Timeouts;
pub use supply::{GpuRails, MediaRails, Power, Rails};
pub use tree::{Block, Inputs, Rail};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-cc";
