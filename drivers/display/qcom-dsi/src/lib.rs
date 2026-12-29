//! # halos-qcom-dsi
//!
//! Single 6G DSI v2.4 link and v3 D-PHY, or v2.10 and v7.2 ([`v7`]). The caller supplies power,
//! byte / escape clocks, a panel's link timing and the lane map.
//!
//! ## Layers
//!
//! [`wire`] packs video and embedded command words. [`ctrl`] owns the
//! host, [`io`] moves packets, and [`phy`] sequences the lane window.
//!
//! ## Who owns what
//!
//! The controller owns the host registers. With command DMA it also
//! owns the command buffer and barrier provider. The display owner
//! coordinates the separate PHY, video source and panel.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `with_dma` | dsi_ctrl_drv_init |
//! | handoff | `Phy::adopt`, `Controller::adopt` or `stop`, `reset_phy` | dsi_display_cont_splash_config |
//! | configure | `Phy::enable`, `Phy::reset_lanes` | dsi_phy_hw_v3_0_enable |
//! | clocks | `Phy::lock`, `Phy::relock`, `Phy::clock_rates` | vco_10nm_set_rate, dsi_pll_enable |
//! | start | `start`, panel commands, `stream` | dsi_ctrl_hw_cmn_host_setup |
//! | refresh | `mode_set`, `take_irq` | dsi_ctrl_async_timing_update |
//! | retain | `suspend`, optional `collapse` | dsi_pre_clkoff_cb |
//! | wake | optional `restore`, `resume` | dsi_post_clkon_cb |
//! | stop | stop source, `stop`, `Phy::unlock`, `Phy::disable` | dsi_ctrl_hw_cmn_ctrl_en |
//!
//! ## Concurrency contract
//!
//! Serialize one host per window, including its IRQ snapshot. Command
//! completion is polled. Finish a non-terminal write batch with `last`
//! or `Controller::flush` before changing the stream. A preflight error
//! leaves earlier buffered writes intact.
//! After cancellation, keep command mappings live,
//! stop the host and restart. Never cut clocks while a transfer is active.
//! If a PLL operation is interrupted, retry [`Phy::unlock`] before
//! disabling the lanes. Retry a cancelled lane reset or power down the PHY.
//! For link retention repeat the interrupted phase with the same PHY,
//! DISP_CC_MISC window and monotonic clock. Serialize the MISC register
//! with users of the display clock bank, including the other DSI link.
//! Restore supplies and register clocks before [`Controller::abort_sleep`]
//! if returning to a cold start. Global pad freezing is platform-owned.
//!
//! ## Wiring it into a kernel
//!
//! Match the PHY rate and link timings to the video producer. Bring up
//! the command path in time for panel initialization. Route the DSI child
//! interrupt from MDSS to the owner of this host.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic source.
pub const DEVICE: &str = "qcom-dsi";
pub mod ctrl;
pub mod error;
pub mod io;
pub mod phy;
pub mod pll;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod v7;
pub mod wire;
pub use ctrl::{CommandWindow, Config, Controller, Core, Irq, Revision, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use phy::{Phy, PhyConfig, PhyState, PhyTimeouts};
pub use pll::PllState;
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
pub(crate) fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, (old & !mask) | (bits & mask));
    Ok(())
}
fn verify(m: &impl Mmio, r: Reg<u32>, mask: u32, expected: u32) -> Result<()> {
    if (read(m, r)? ^ expected) & mask != 0 {
        return Err(Error::Device(Fault::Power(r.offset as u32)));
    }
    Ok(())
}
fn posted(m: &impl Mmio, r: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    m.write(r, value);
    verify(m, r, mask, value)
}
use hw::{Mmio, Reg};
