//! Static dispatch for the SDHCI operations that differ between hosts.
//!
//! The default type implements the standard register protocol. Vendor
//! implementations own any extra resources. The request path only calls
//! synchronous hooks with no access to the clock, diagnostics or sleep.

use core::future::{Future, ready};
use hw::{Diag, DmaBuffer, Hal, Mmio, Sleep};

use crate::card::Card;
use crate::{Controller, Ios, PowerMode, Result, SignalVoltage, Timing};

/// Standard SDHCI, including the PCI quirks in [`crate::quirks`].
#[derive(Debug, Copy, Clone)]
pub struct Standard;

mod sealed {
    pub trait Sealed {}
}
pub(crate) use sealed::Sealed;
impl Sealed for Standard {}

/// Synchronous host differences. Sealed to the host protocols in this crate.
pub trait Host: Sealed + Sized {
    /// Validate host traffic, allowing a recovery reset when `reset` is true.
    fn check_power(&self, _reset: bool) -> Result<()> {
        Ok(())
    }

    /// Whether commands may use this controller's clock path. Vendor
    /// clocks can require calibration after the bus supply is ready.
    fn check_clock(&self) -> Result<()> {
        Ok(())
    }

    /// External card detection, when the controller's input is unwired.
    fn present(&self) -> Option<bool> {
        None
    }

    /// External write protect sample.
    fn read_only(&self) -> Option<bool> {
        None
    }

    /// Linux `sdhci_ops::set_cdr`. Runs immediately before COMMAND.
    fn before_command<M: Mmio>(&self, _regs: &M, _opcode: u8, _read: bool) {}

    /// Longer software timeout for host-specific hardware counters.
    fn data_timeout(&self, _hz: u32, _count: u8) -> core::time::Duration {
        core::time::Duration::ZERO
    }

    /// Host Control 2 encoding at the selected bus clock.
    fn uhs_mode(&self, timing: Timing, _hz: u32) -> u16 {
        timing.uhs_mode().unwrap_or(0)
    }

    /// Preferred SD driver strength, subject to host and card support.
    fn sd_driver(&self) -> crate::DriverType {
        crate::DriverType::B
    }

    /// Supply limit for CMD6 current selection, in mA.
    fn sd_current(&self, reported: u32) -> u32 {
        reported
    }

    /// The slot has an explicit speed and signalling policy for UHS and HSx00.
    fn fast_modes(&self) -> bool {
        false
    }
}

impl Host for Standard {}

/// Control operations. Each future borrows the controller for one transition.
/// The standard host requires a barrier only when submitting commands.
pub trait Platform<H: Sleep + Diag>: Host {
    /// Restore vendor defaults and arm the power controller before the first reset.
    fn prepare<M: Mmio, D: DmaBuffer>(
        _c: &mut Controller<M, D, Self>,
        _hal: &H,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }

    /// Optional card reset before eMMC identification.
    fn reset_card<M: Mmio, D: DmaBuffer>(
        _c: &mut Controller<M, D, Self>,
        _hal: &H,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }

    /// Service requests triggered by SOFTWARE_RESET before polling for completion.
    fn resetting<M: Mmio, D: DmaBuffer>(
        _c: &mut Controller<M, D, Self>,
        _hal: &H,
        _mask: u8,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }

    /// Mask vendor interrupts and release votes on removal.
    fn remove<M: Mmio, D: DmaBuffer>(
        _c: &mut Controller<M, D, Self>,
        _hal: &H,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }

    /// Set the card clock.
    fn clock<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        hal: &H,
        hz: u32,
    ) -> impl Future<Output = Result<()>> {
        c.standard_clock(hal, hz)
    }

    /// Restore the saved card clock after CMD5 and CMD7.
    fn restore_clock<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
    ) -> impl Future<Output = Result<()>> {
        c.set_clock(h, c.ios().clock)
    }

    /// Request VDD on or off.
    fn power<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        hal: &H,
        mode: PowerMode,
        vdd_bit: u8,
    ) -> impl Future<Output = Result<()>> {
        c.standard_power(hal, mode, vdd_bit)
    }

    /// Apply timing, width, power and clock as a unit.
    fn ios<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        hal: &H,
        ios: Ios,
    ) -> impl Future<Output = Result<()>> {
        c.standard_ios(hal, ios)
    }

    /// Switch signalling voltage with SDCLK stopped.
    fn voltage<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        hal: &H,
        v: SignalVoltage,
    ) -> impl Future<Output = Result<()>> {
        c.standard_voltage(hal, v)
    }

    /// Tune using the hardware sequencer or issued tuning blocks.
    fn tune<M: Mmio, D: DmaBuffer, S: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        hal: &H,
        card: &Card,
        _scratch: &mut S,
    ) -> impl Future<Output = Result<Option<u32>>>
    where
        H: Hal,
    {
        use crate::wire::cmd::opcode;
        let op = if card.is_sd() {
            opcode::SEND_TUNING_BLOCK
        } else {
            opcode::SEND_TUNING_BLOCK_HS200
        };
        c.standard_tuning(hal, op)
    }
}

impl<H: Sleep + Diag> Platform<H> for Standard {}
