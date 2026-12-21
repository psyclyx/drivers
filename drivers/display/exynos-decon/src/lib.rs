//! Samsung CAL 9865 DECON mixer and scanout.
//!
//! ## Layers
//!
//! [mixer] validates window sets and maps hardware blend factors.
//! [timing] calculates frame, FIFO and compression geometry. [Controller]
//! owns the frame trigger, latch and output path.
//!
//! ## Who owns what
//!
//! Supply a [Config] describing one controller, its assigned windows and
//! a downstream mode. Map [Registers] separately. Enable the bus and
//! clocks externally. DPP input channels and writeback run independently.
//! The caller reserves shared FIFOs, encoder banks and interface selectors.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | decon_probe |
//! | handoff | `adopt` | decon_get_bootloader_config |
//! | reset | `reset` | decon_reg_reset |
//! | configure | `configure` | decon_reg_init |
//! | start | `submit`, `poll`, `commit` | decon_reg_start |
//! | run | `mode_set`, `wait_frame` | decon_reg_set_mres, decon_irq_handler |
//! | stop | `stop` | decon_reg_stop |
//! | recover | `recover` | decon_reg_reset |
//!
//! ## Concurrency contract
//!
//! Serialize display commits, changes to the shared clock register and
//! programming of shared interface selectors. Program source channels
//! before the commit and retain old DMA mappings through retirement.
//! With a split IRQ handler, deliver its [Irq] to the owner and avoid
//! simultaneous polling of the same frame events. A shadow latch marks
//! when new registers become active. Frame completion is a later event.
//!
//! ## Wiring it into a kernel
//!
//! Bind window IDs to the input channels assigned by the display owner.
//! Connect the selected output to the configured DSI or writeback path.
//! Use the frame-done event to retire the previous frame's resources.
//!
//! linux: display/samsung/cal_9865/{regs-decon.h,decon_reg.c}.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod gamut;
pub mod mixer;
#[cfg(kani)]
mod proofs;
pub mod quality;
pub mod regs;
pub mod timing;
pub use ctrl::{
    Config, Controller, Frame, Irq, IrqHandle, QualityUpdate, Registers, State, Stop, Thresholds,
    Timeouts, Urgent,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Mmio, Reg};
pub use mixer::{Source, Window};
pub use timing::{Engine, Fifo, Output, Timing, Trigger};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-decon";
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
