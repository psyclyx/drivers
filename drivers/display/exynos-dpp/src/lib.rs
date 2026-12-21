//! Samsung CAL 9865 display preprocessing and writeback.
//!
//! ## Layers
//!
//! [layout] checks a [Frame] and derives hardware addresses and ratios.
//! [hdr] describes the optional per-layer color pipeline. [Controller]
//! manages the DMA, preprocessor, line memory and shadow registers.
//!
//! ## Who owns what
//!
//! Supply clocked [Registers] for one [Channel]. [scanout::Image] contains
//! DMA segments. Keep those mappings live until DECON disables the window
//! or latches a replacement and the last old transfer has completed.
//! For noncoherent payloads see [scanout::Plane::prepare] and
//! [scanout::Plane::complete]. The controller issues DMA fences.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | dpp_probe |
//! | handoff | `adopt` | dpp_get_tdm_config |
//! | reset | `reset` | dpp_reg_deinit |
//! | configure | `configure` | dpp_reg_init |
//! | protection | `Protection::set` | set_protection |
//! | start | `submit` | dpp_reg_configure_params |
//! | run | `poll`, `on_irq`, `finish` | dpp_dma_irq_handler |
//! | stop | `stop` | dpp_reg_deinit |
//! | recover | `recover` | dpp_reg_init |
//!
//! ## Concurrency contract
//!
//! Submit with the DECON trigger masked, then commit the corresponding
//! window and unmask the trigger. Use one consumer for [Irq] events.
//! Serialize updates to a shared coefficient bank and use matching
//! filters for simultaneously scaled layers in that bank. The owner
//! coordinates display power, interconnect bandwidth and mixer resources.
//! Keep one [Protection] mask for all channels and serialize transitions
//! while the corresponding transfers are idle. Defer histogram and CRC
//! changes and route shared register writes via the monitor while any
//! protected channel is active or has an uncertain transition.
//! To reset, disable the upstream trigger and stop the window first.
//!
//! ## Wiring it into a kernel
//!
//! Map the source planes into the DMA domain of the selected channel.
//! Program the channel before enabling its mixer window. For writeback,
//! wait for output completion and synchronize the destination for CPU
//! access before handing it to a reader.
//!
//! linux: display/samsung/cal_9865/{dpp_reg,hdr_reg}.c,
//! exynos_drm_{dpp,format,writeback}.c.
#![no_std]
#![forbid(unsafe_code)]
mod coeff;
pub mod ctrl;
pub mod error;
pub mod hdr;
pub mod layout;
mod partial;
pub use partial::Partial;
mod program;
pub mod protection;
pub use protection::Protection;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Path, Registers, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use hw::{Mmio, Reg};
pub use layout::{Afbc, Channel, Encoding, Frame, Layout, Plan, Sbwc};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-dpp";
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
