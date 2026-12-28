//! Qualcomm Snapdragon Display Engine 13.0, as in SM8850.
//!
//! ## Layers
//!
//! [format] describes packed RGB buffers, linear or UBWC. [pipe] fetches
//! them through DMA0 to DMA5, [mixer] blends them in a pair of mixers,
//! [compression] runs two DSC 1.2 encoders on one stream and [tear] paces
//! transfers by the panel's tear signal.
//! [monitor] sends a second scene to the DisplayPort source and [writeback]
//! composes one into memory.
//!
//! ## Who owns what
//!
//! Supply powered MDSS and VBIF windows, the DSI link configuration, and
//! mapped buffers. The caller controls clocks, interconnect votes, IOMMU,
//! host, PHY and panel. [Controller] owns CTL0, LM0 and LM1, PP0 and PP1,
//! DSC0 and DSC1, INTF1 and the pipes named in [Config::pipes].
//! [Monitor] owns CTL1, LM2 and LM3, PP2 and PP3 and INTF0. [Writeback] owns
//! CTL2, LM4 and LM5, PP4 and PP5 and WB2. Give each path its own pipes.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `revision` | sde_hw_catalog_init |
//! | firmware display | `handoff`, then `stop` | sde_kms_cont_splash_config |
//! | reset | `reset` | sde_hw_ctl_reset_control |
//! | configure | `configure` | sde_encoder_phys_cmd_enable |
//! | run | `submit`, `finish`, `commit`, `poll` | sde_encoder_kickoff |
//! | stop | `stop` | sde_encoder_phys_cmd_disable, sde_vbif_halt_xin_mask |
//! | recover | `recover` | sde_encoder_helper_hw_reset |
//!
//! ## Concurrency contract
//!
//! The paths share interrupt enables and bus words. Never run a setup, stop
//! or recovery of two paths at once. Frames of different paths may overlap.
//!
//! A caller whose votes change in hardware calls `hand_over` before each
//! frame that comes with a [Flush]. See [arbiter].
//!
//! Serialize commits. Complete each with polling or a split [IrqHandle].
//! Both the old and the new buffers stay mapped until a frame completes.
//!
//! ## Wiring it into a kernel
//!
//! Vote for clocks and bandwidth, bring up the DSI host and PHY and turn the
//! panel on, then submit. The DSI host and this block share one link value.
//!
//! linux: display-drivers/msm/sde and canoe-sde-common.dtsi.
#![no_std]
#![forbid(unsafe_code)]
pub mod arbiter;
mod bus;
pub mod compression;
pub mod ctrl;
pub mod error;
pub mod format;
pub mod mixer;
pub mod monitor;
mod path;
pub mod pipe;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod scaler;
pub mod tear;
pub mod writeback;
pub use arbiter::Flush;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Position, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use format::{Footprint, Layout};
use hw::{Mmio, Reg};
pub use mixer::{Color, Fill, Frame};
pub use monitor::{Blank, Monitor, MonitorIrq, Raster, Settings, Stage};
pub use pipe::{Pipe, Pipes, Plane};
pub use tear::Tear;
pub use writeback::{Setup, Target, Writeback};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-sde13";
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, (old & !mask) | (bits & mask));
    Ok(())
}
