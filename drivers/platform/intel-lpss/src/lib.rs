//! # halos-intel-lpss
//!
//! A pure, verified, `no_std` driver for the Intel Low Power Subsystem
//! (LPSS) glue: the private register block that wraps each LPSS I2C,
//! UART or SPI host controller on Skylake-and-later PCHs and Broxton-class
//! SoCs. The hardware knowledge of Linux `drivers/mfd/intel-lpss.c`,
//! `intel-lpss-pci.c` and `intel-lpss-acpi.c`, without the kernel: no MFD
//! core, no clock framework, no PM QoS, no debugfs.
//!
//! The block says which controller sits behind it and holds it in reset;
//! this crate identifies it, brings it out of reset, sets its clock and
//! latency tolerance, saves and restores it across suspend, and hands the
//! caller the controller's register window. It does not drive the
//! controller: an LPSS I2C function is a `halos-i2c-designware`
//! controller, a UART a DesignWare 8250 (`halos-uart8250`), the SPI a
//! PXA2xx SSP. The caller composes them (driver → driver edges are not
//! allowed), handing each its input clock ([`Controller::clock_rate`]) and
//! the row's software-node properties ([`Props`]) as plain configuration,
//! as Linux's `intel-lpss` hands them to the child driver; see "Wiring it
//! into a kernel".
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the private block (`LPSS_PRIV_*`) with Linux's names, the BAR layout (`LPSS_DEV_*`, `LPSS_IDMA64_*`) |
//! | [`wire`] | pure: the fractional clock divider (`rational_best_approximation`, the power-of-two prescale), the LTR encoding, the function type |
//! | [`quirks`] | the `*_info` rows, `intel_lpss_pci_ids[]`, `intel_lpss_acpi_ids[]`, `QUIRK_*` keyed on `PciKey` |
//! | [`ctrl`] | [`Config`], [`Controller`]: attach, `init_pci`, `init`, the cells, clock, LTR, suspend/resume |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller maps BAR 0 (4 KiB) and gives this crate the private block
//! as an [`Mmio`](hw::Mmio) (`Window::new(bar0, LPSS_PRIV_OFFSET)`, as
//! Linux maps `lpss->priv` on its own) and the BAR's bus address; it
//! keeps the host controller's window (`Window::new(bar0, 0)`) for that
//! controller's driver and the iDMA window for a DMA engine driver.
//!
//! * one [`Controller<M>`] per LPSS function: the private block, the
//!   [`Config`] (row, quirks, BAR address), the function type and the
//!   cached LTR values;
//! * the suspend context ([`ctrl::Saved`]) is the caller's between
//!   [`Controller::suspend`] and [`Controller::resume`].
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. The private block and the host controller's registers are
//! disjoint, so the `Controller` and the host controller's driver can live
//! in different contexts; the host controller must not be touched while
//! the block holds it in reset (before [`Controller::init`], after
//! [`Controller::suspend`]).
//!
//! ## Waiting
//!
//! None: Linux's LPSS code never waits, and neither does this crate. No
//! `Timeouts`, no `Sleep`.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `LPSS_PRIV_CAPS`; writes nothing); [`Config::for_pci`] / [`Config::for_acpi`] | `intel_lpss_pci_probe` → `intel_lpss_probe` → `intel_lpss_assign_devs` |
//! | handoff | [`Controller::init_pci`] (bus master, MWI) | `pci_set_master`, `pci_try_set_mwi` |
//! | reset | [`Controller::init`]: reset asserted then released | `intel_lpss_init_dev` |
//! | configure | [`Controller::init`] (remap, SSP DMA glue, divider quirk), [`set_clock_rate`](Controller::set_clock_rate), [`set_latency_tolerance`](Controller::set_latency_tolerance) | `intel_lpss_init_dev`, `intel_lpss_register_clock`, `intel_lpss_ltr_set` |
//! | start | [`Controller::cells`]: the caller attaches the host controller (and iDMA) driver to their windows; [`enable_clock`](Controller::enable_clock) | `mfd_add_devices`, the child's `clk_prepare_enable` |
//! | stop | [`Controller::suspend`] | `intel_lpss_suspend` |
//! | recover | [`Controller::resume`] | `intel_lpss_resume` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI):
//!   key  = PciKey::read_from(&pci)
//!   cfg  = Config::for_pci(key, bar0_bus_addr)?            // None: not an LPSS function
//!   lpss = Controller::new(Window::new(&bar0, LPSS_PRIV_OFFSET), cfg)?
//!   lpss.init_pci(&pci);
//!   lpss.init(hal)?;                                       // out of reset, remapped
//!   let cells = lpss.cells();
//!   match cells.function {
//!     Function::I2c => {                                   // halos-i2c-designware (platdrv)
//!       let Props::I2c { sda_hold_ns, sda_fall_ns, scl_fall_ns } = cfg.info.props;
//!       let fw  = FwTimings { bus_freq_hz: acpi_speed, sda_hold_ns, sda_fall_ns, scl_fall_ns };
//!       let dwc = i2c_designware::Config::for_platform(Some(lpss.clock_rate()? / 1000), &fw);
//!       let dw  = i2c_designware::Controller::new(Window::new(&bar0, cells.dev.start), dwc)?;
//!       dw.init(hal).await?;
//!     }
//!     Function::Uart => { lpss.set_clock_rate(baud * 16)?; lpss.enable_clock()?; /* 8250 at cells.dev */ }
//!     Function::Spi  => { lpss.set_clock_rate(spi_hz)?; lpss.enable_clock()?;    /* pxa2xx at cells.dev */ }
//!   }
//! PM QoS: lpss.set_latency_tolerance(Some(us))?
//! suspend: let ctx = lpss.suspend(hal)?;   resume: lpss.resume(hal, &ctx);
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "intel-lpss";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Cells, Config, Controller, Saved, State};
pub use error::{Error, Invalid, Result, Unsupported, Vocab};
pub use quirks::{Board, Info, Props, Quirks, SspType, board_for, quirks_for};
pub use regs::LPSS_PRIV_OFFSET;
pub use wire::Function;
