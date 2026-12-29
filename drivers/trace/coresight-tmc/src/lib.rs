//! # halos-coresight-tmc
//!
//! Arm Trace Memory Controller. ETB and ETF on-chip trace, hardware
//! FIFO links and ETR trace to external memory.
//!
//! ## Layers
//!
//! [`wire`] decodes capabilities and packs AXI and scatter/gather
//! fields. [`Storage`] keeps all DMA mappings alive. [`Controller`] owns
//! a single independently claimed TMC. [`regs`] names its registers.
//!
//! ## Who owns what
//!
//! The host supplies an authorized 4 KiB mapping, clocks, CTI wiring
//! and exclusive DMA storage. Use [`Controller::new`] for an on-chip
//! sink or FIFO, [`Controller::external`] for an ETR memory capture or
//! [`Controller::peer`] for a downstream peripheral. Address
//! translations, isolation and any external clock gates belong to the host.
//!
//! ## Concurrency contract
//!
//! Serialize all control and drain calls. Start the sink and any FIFO
//! links before enabling upstream sources. Halt sources and flush links
//! in upstream order before freezing the sink. No interrupt is required.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, external, identify | tmc_probe, tmc_etr_setup_caps |
//! | configure | start | tmc_etb_enable_hw, tmc_etr_enable_hw, tmc_etf_enable_hw |
//! | run | status, position, read_live | tmc_get_memwidth, tmc_sync_etr_buf, tmc_sg_get_rwp_offset |
//! | stop | freeze, drain, stop | tmc_flush_and_stop, tmc_etb_dump_hw, tmc_disable_hw |
//! | recover | stop, start | coresight_disclaim_device, coresight_claim_device |
//!
//! ## Wiring it into a kernel
//!
//! Choose [`Config`] from the fabric capabilities. Only supply
//! scatter/gather buffers when the integration supports table walks.
//! For live ETR data use [`Controller::position`] at startup and
//! [`Controller::read_live`] for completed ranges only.
//! `freeze` stops writes and takes one chronological snapshot. `drain`
//! reads it in bounded chunks. `stop` may also discard an unread capture.
//! Retry `stop` after cancellation or timeout. Keep mappings pinned until
//! successful stop or externally established isolation, even on removal.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod storage;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use storage::Storage;
pub use wire::{Caps, Capture, Config, Kind, Mode, Profile, Status, Timeouts};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-tmc";
