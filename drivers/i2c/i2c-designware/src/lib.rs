//! # halos-i2c-designware
//!
//! A pure, verified, `no_std` driver for the Synopsys DesignWare
//! `DW_apb_i2c` controller as an I2C master: the hardware knowledge of
//! Linux `drivers/i2c/busses/i2c-designware-{common,master}.c`, the
//! per-board parameters of `i2c-designware-pcidrv.c`, and the clock and
//! firmware timings `i2c-designware-platdrv.c` takes from its parent or
//! the firmware, without the kernel: no regmap, no completion, no
//! runtime PM, no slave mode, no interrupt plumbing. The controller
//! implements [`i2c::I2c`], so every `halos-i2c` client (and, through
//! [`i2c::Emulated`], every SMBus client) runs on it.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the `DW_IC_*` registers and bits with Linux's names, `bitfield!` types |
//! | [`timing`] | pure: SCL HCNT/LCNT (`i2c_dw_scl_hcnt`/`_lcnt`, `i2c_dw_set_timings_master`), speed selection, SDA hold, FIFO depths, the per-step FIFO budgets |
//! | [`abort`] | pure: `IC_TX_ABRT_SOURCE` decoded (`abort_sources[]`, `i2c_dw_handle_tx_abort`'s classification) |
//! | [`quirks`] | `dev->flags` as `flags!`, the pcidrv board table, `board_for` |
//! | [`xfer`] | the data path: [`Transfer`] and its sync service step (`i2c_dw_isr_master` and what it calls) |
//! | [`ctrl`] | [`Config`]/[`Timeouts`], [`Controller`]: attach, `init`, `disable`, the polled transfer, recovery; `impl I2c` |
//! | [`access`] | the byte-swapped and 16-bit register access modes as `Mmio` wrappers |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the controller's
//! 256-byte register block (PCI BAR 0, or a platform memory resource) and
//! `Sleep + Diag` for the clock, sleeping and logging. There is no
//! DMA and no fence: every exchange with the device is a register access.
//!
//! * one [`Controller<M>`] per controller: the register handle, the
//!   [`Config`], what attach read ([`ctrl::HwInfo`]: FIFO depths, SCL
//!   counts, `IC_CON`, functionality) and the [`Transfer`] in flight.
//! * the messages are the caller's: [`i2c::Msg`]s borrowed for the
//!   duration of one transfer and handed to every step.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability here. An I2C bus runs
//! one transfer at a time; every method takes `&mut self`, so Linux's bus
//! lock is the caller's `&mut`. An interrupt-driven caller splits the
//! controller three ways: an [`IrqHandle`] (the register block alone,
//! `M: Clone`) in its interrupt context, whose `take_irq` says whether the
//! interrupt is ours and masks the line; the `Controller` wherever the
//! transfer's owner runs, which applies it with [`Controller::on_irq`];
//! and the messages, which stay the caller's throughout. A long control
//! operation (`init`, a bus-idle wait) never holds the handle.
//!
//! ## Waiting
//!
//! [`Controller::service`], [`IrqHandle::take_irq`] and
//! [`Controller::on_irq`] never wait: a step
//! reads `IC_INTR_STAT` (or `IC_RAW_INTR_STAT` with the software mask),
//! clears each pending interrupt through its `IC_CLR_*` register, drains
//! the RX FIFO and refills the TX FIFO. The `async fn`s wait through
//! `hw::wait::{bit, until}` under the `Bound`s in [`Timeouts`]
//! (`LINUX` holds Linux's: the 1 s adapter timeout, the 20 ms bus-idle
//! wait, the 100 µs abort and 2.5 ms disable loops of `__i2c_dw_disable`),
//! carried in [`Config::timeouts`]. [`I2c::transfer`](i2c::I2c::transfer)
//! polls the service step every `Timeouts::transfer.poll` (Linux's
//! `ACCESS_POLLING` loop: `usleep_range(3, 25)`).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `IC_COMP_TYPE`, `IC_COMP_VERSION`, `IC_SDA_HOLD`, `IC_COMP_PARAM_1`, `IC_CON`; writes nothing); [`Config::for_pci`] or [`Config::for_platform`] | `i2c_dw_pci_probe` / `dw_i2c_plat_probe` → `i2c_dw_probe` up to `i2c_dw_init` |
//! | handoff | [`Controller::init`]'s disable: a controller the firmware left enabled or holding the bus is aborted (`IC_ENABLE.ABORT`) and disabled | `__i2c_dw_disable` |
//! | reset | [`Controller::init`] | `i2c_dw_init` |
//! | configure | [`Controller::init`] (SCL counts, SDA hold, FIFO thresholds, `IC_CON`) | `i2c_dw_write_timings`, `i2c_dw_configure_mode` |
//! | start | [`I2c::transfer`](i2c::I2c::transfer), or [`Controller::begin`] + [`service`](Controller::service)/[`on_irq`](Controller::on_irq) + [`end`](Controller::end) | `i2c_dw_xfer` → `i2c_dw_xfer_init`, `i2c_dw_isr` |
//! | stop | [`Controller::disable`] | `i2c_dw_disable` (remove, runtime suspend) |
//! | recover | automatic: re-init after a transfer timeout or a master stuck active, SDA-stuck bus clear when the firmware enabled `BUS_CLEAR_CTRL`, retries on arbitration loss; explicit: [`Controller::recover`] after the caller's GPIO recovery | `i2c_recover_bus` + `i2c_dw_init`, `__i2c_transfer`'s retries |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?        // pcidrv row; None = not ours
//!   cfg  = cfg.with_acpi(&acpi_params)                       // SSCN/FMCN/FPCN/HSCN, if the platform has them
//!   dw   = Controller::new(bar0, cfg)?                       // all ones → Error::Gone
//!   dw.init(hal).await?
//!
//! probe (Intel LPSS function: intel-lpss-pci + platdrv; the caller composes):
//!   lpss = intel_lpss::Controller::new(Window::new(&bar0, LPSS_PRIV_OFFSET),
//!            intel_lpss::Config::for_pci(key, bar0_bus_addr)?)?
//!   lpss.init(hal)?                                          // out of reset, remapped
//!   let Props::I2c { sda_hold_ns, sda_fall_ns, scl_fall_ns } = lpss.config().info.props
//!   cfg  = Config::for_platform(Some(lpss.clock_rate()? / 1000),
//!            &FwTimings { bus_freq_hz: acpi_speed, sda_hold_ns, sda_fall_ns, scl_fall_ns })
//!   dw   = Controller::new(Window::new(&bar0, lpss.cells().dev.start), cfg)?
//!
//! probe (device tree / ACPI): Config::for_platform(clk_khz, &fw_timings).with_flags(match_data)
//!
//! client (any halos-i2c client):
//!   Client::new(Addr::new(0x50)).write_read(&mut dw, hal, &[0], &mut buf).await?;
//!   let mut smbus = Emulated(&mut dw);                       // SMBus over I2C, RECV_LEN included
//!
//! interrupt-driven:
//!   irq = dw.irq_handle()                                    // to the interrupt context
//!   dw.begin(hal, &msgs).await?
//!   in the irq:   let i = irq.take_irq(); if i != Irq::None { hand i to the owner }
//!   owner:        if dw.on_irq(i, &mut msgs) == Progress::Done { wake }
//!   dw.end(hal).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "i2c-designware";

#[cfg(test)]
extern crate std;

pub mod abort;
pub mod access;
pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod regs;
pub mod timing;
pub mod xfer;

#[cfg(kani)]
mod proofs;

pub use abort::{AbortSource, Cause};
pub use ctrl::{
    AcpiCounts, AcpiParams, Config, Controller, FwTimings, HwInfo, IrqHandle, Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use quirks::{Board, Chip, Flags, board_for};
pub use timing::{SclCounts, Speed};
pub use xfer::{Geometry, Irq, Progress, Transfer, take_irq};
