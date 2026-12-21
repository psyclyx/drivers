//! ST54 host access on a package shared with an NFC controller.
//!
//! Claim [`nfc::Endpoint::Element`] on the package before opening it.
//! A pending reset blocks contactless access until the same controller
//! retries through [`Port::recover`]. The caller holds the power vote
//! through hardware shutdown and [`Port::stop`].
//!
//! linux: st54spi_power_set, st54spi_release, st21nfc_dev_ioctl.
use crate::{Controller, Invalid, Pins, Release, Result, State};
use hw::{Diag, Sleep};
use nfc::{Endpoint::Element, Package};

/// Temporary binding for direct SPI access and reset sequencing.
pub struct Port<'a> {
    controller: &'a mut Controller,
    package: &'a mut Package,
}
impl Controller {
    /// Bind the package owner. Claims are explicit so that supplies can
    /// be enabled before a reset starts.
    pub fn shared<'a>(&'a mut self, package: &'a mut Package) -> Port<'a> {
        Port {
            controller: self,
            package,
        }
    }
}
impl Port<'_> {
    /// Start a new hardware session. Shared reset pins require exclusive
    /// ownership even when the other interface is idle.
    pub async fn start(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.controller.state(), State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let reset = self.package.reset(Element).map_err(Invalid::Package)?;
        self.controller.start(pins, h).await?;
        reset.complete();
        Ok(())
    }
    /// Adopt a prepared interface without changing package signals.
    pub fn handoff(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.package.check(Element).map_err(Invalid::Package)?;
        self.controller.handoff(h)
    }
    /// Check a transfer borrow. Use this for data operations only.
    /// Route resets and shutdown through the shared port.
    pub fn access(&mut self) -> Result<&mut Controller> {
        self.package.check(Element).map_err(Invalid::Package)?;
        Ok(self.controller)
    }
    /// Complete failed or interrupted reset after idling the SPI master.
    pub async fn recover(
        &mut self,
        pins: &mut impl Pins,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        let reset = self.package.reset(Element).map_err(Invalid::Package)?;
        self.controller.recover(pins, h).await?;
        reset.complete();
        Ok(())
    }
    /// Park outputs and return the claim. True retains the supply vote.
    pub fn stop(&mut self, pins: &mut impl Pins, h: &(impl Diag + ?Sized)) -> Result<bool> {
        let release = if self.package.retain(Element).map_err(Invalid::Package)? {
            Release::Retain
        } else {
            Release::Idle
        };
        self.controller.stop(pins, h, release)?;
        self.package
            .release(Element)
            .map_err(|e| Invalid::Package(e).into())
    }
}
