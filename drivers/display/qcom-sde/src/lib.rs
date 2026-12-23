//! Qualcomm Snapdragon Display Engine 6.6.
//!
//! ## Layers
//!
//! [format] maps scanout images into linear, tiled and UBWC fetches.
//! [pipe] programs VIG0 and DMA0, [mixer] routes two rectangles per pipe,
//! [color] controls DSPP0, [security] selects secure address domains
//! and [timing] drives the downstream DSI host.
//!
//! ## Who owns what
//!
//! Supply powered MDSS and VBIF windows, the DSI link configuration, and
//! mapped buffers. The caller controls clocks, interconnect votes, IOMMU,
//! host, PHY and panel. [Controller] owns CTL0, LM0, DSPP0, PP0 and INTF1.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `revision` | sde_hw_catalog_init |
//! | handoff | `handoff`, `adopt` or `stop` | sde_kms_cont_splash_config |
//! | reset | `reset` | sde_hw_ctl_reset_control |
//! | configure | `configure`, `corners` | sde_hw_intf_setup_timing_engine |
//! | start | `submit`, `finish` | sde_encoder_phys_trigger_start |
//! | protected DMA | `submit_protected`, `commit_protected` | sde_hw_sspp_setup_secure |
//! | direct translation | `enter_direct`, `leave_direct` | _sde_kms_secure_ctrl |
//! | color | `submit_color`, `read_histogram` | sde_cp_crtc_apply_properties |
//! | run | `commit`, `mode_set`, `poll` | sde_crtc_atomic_flush |
//! | stop | `stop` | sde_vbif_halt_xin |
//! | second picture | [overlay::Overlay] instead of all of these | sde_plane_sspp_atomic_update |
//! | recover | `recover` | sde_encoder_helper_hw_reset |
//!
//! ## Concurrency contract
//!
//! When sharing the MDSS parent, read [mdss::IrqHandle] before calling
//! each selected child. Use [IrqHandle] for [mdss::Sources::MDP].
//! Serialize commits. Complete each with polling or a split [IrqHandle].
//! Deliver all captured events in order before the next submission.
//! Supply coherent storage or synchronize each plane before publishing it.
//! The new frame stays live until replaced or the display is drained.
//!
//! ## Wiring it into a kernel
//!
//! Provide the powered display registers, memory mappings and bandwidth
//! votes before enabling scanout. Set the DSI host and SDE to matching
//! timings and route display interrupts through the shared MDSS parent.
//!
//! linux: techpack/display/msm/sde and holi-sde-common.dtsi.
#![no_std]
#![forbid(unsafe_code)]
pub mod color;
pub mod compression;
pub mod corner;
pub mod ctrl;
pub mod error;
pub mod format;
pub mod mdss;
pub mod mixer;
pub mod overlay;
pub mod pipe;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod security;
pub mod timing;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Position, State, Tap, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use format::{Footprint, Layout, Memory, Packing};
use hw::{Mmio, Reg};
pub use mixer::{Color, Fill, Frame};
pub use pipe::{Multirect, Pipe, Plane, Scaler};
pub use security::Domain;
pub use timing::{Dither, Tear, Timing};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-sde";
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
