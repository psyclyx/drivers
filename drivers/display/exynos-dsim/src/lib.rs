//! Samsung Exynos DSIM and D-PHY, CAL 9865.
//!
//! ## Layers
//!
//! [clock] calculates the fractional PLL, escape clock and PHY timings.
//! [timing] derives line, DSC, tearing-effect and underrun settings.
//! [Controller] owns the link and PHY sequence. [io] implements [dsi::Dsi]
//! with packet FIFOs, BTA, packet-go batching and response validation.
//!
//! ## Who owns what
//!
//! The host supplies independently mapped DSIM, D-PHY, analog bias and
//! DISP SYSREG windows plus a [Config]. Enable power domains and external
//! clocks first. Serialize changes to the shared reset and bias windows
//! with the other DSIM instance. Set up scanout separately.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | dsim_probe |
//! | handoff | `adopt` | dsim_enable |
//! | configure | `configure` | dsim_reg_init |
//! | start | `start` | dsim_reg_start |
//! | run | `transfer`, `mode_set`, `hop` | dsim_host_transfer, dsim_set_hs_clock |
//! | suspend | `suspend`, `resume` | dsim_reg_stop_and_enter_ulps |
//! | stop | `stop` | dsim_reg_stop |
//! | recover | `recover` | dsim_reg_function_reset |
//!
//! ## Concurrency contract
//!
//! Serialize packet submission and mode changes. The interrupt handle
//! owns frame/TE events only. The owner collects packet and error events
//! synchronously or through a bounded wait. Drain the link and quiesce
//! scanout before changing timing, hopping the PLL or suspending.
//!
//! ## Wiring it into a kernel
//!
//! Supply PHY timings for the reference clock and the panel's lane rate.
//! Route the panel's DSI transactions through the host and forward the
//! tearing-effect and frame events to the display owner. Keep the link
//! powered through the final panel commands.
//!
//! linux: display/samsung/cal_9865/{regs-dsim.h,dsim_reg.c} and
//! display/samsung/exynos_drm_dsim.c.
#![no_std]
#![forbid(unsafe_code)]
pub mod clock;
pub mod ctrl;
pub mod error;
pub mod io;
mod phy;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod table;
pub mod timing;
pub use clock::{Clock, Dither, Pms};
pub use ctrl::{Config, Controller, Ddi, Instance, Irq, IrqHandle, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Mmio, Reg};
pub use timing::{Mode, Timing};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-dsim";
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
