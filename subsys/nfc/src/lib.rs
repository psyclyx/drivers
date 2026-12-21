//! Ownership of an NFC controller and a secure element on a shared package.
//!
//! The host keeps one [`Package`] for both drivers. Serialize access
//! from their workers. A reset remains pending across a transport error
//! or a dropped future. Only the same endpoint may retry that reset.
//! The package tracks reset ownership, power retention and use of the
//! element by the NFC controller. Regulators, GPIOs, RF discovery and
//! access-control policy are independent.
//!
//! linux: st21nfc_dev_ioctl ST21NFC_USE_ESE and ST54SPI_CB_RESET_*,
//! st54spi_power_set, st54spi_release.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "nfc";

/// Independent host interfaces of the package.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Endpoint {
    /// NFC controller.
    Controller,
    /// Secure element reached directly by the host.
    Element,
}
impl Endpoint {
    const fn mask(self) -> u8 {
        match self {
            Self::Controller => 1,
            Self::Element => 2,
        }
    }
}
/// Electrical reset domains. Use [`Self::Shared`] if resetting one side
/// can disturb the other, even when there are two physical pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domains {
    /// A reset requires the other owner to be closed.
    Shared,
    /// Either side can be reset while the other remains powered.
    Separate,
}
/// An ownership transition was rejected. No claims changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The caller does not own the interface.
    Closed,
    /// A reset has not completed.
    Reset(Endpoint),
    /// Another interface or a contactless route needs the element.
    Busy,
}
/// Claims on one package. The controller and the direct host may both
/// be open. The host and the contactless route cannot both use the element.
pub struct Package {
    domains: Domains,
    open: u8,
    routed: bool,
    resetting: Option<Endpoint>,
}
impl Package {
    /// No initial claims. During handoff register every active user.
    pub const fn new(domains: Domains) -> Self {
        Self {
            domains,
            open: 0,
            routed: false,
            resetting: None,
        }
    }
    /// Is either user still holding a vote for the shared supplies?
    pub const fn powered(&self) -> bool {
        self.open != 0
    }
    /// Has the host reserved this interface?
    pub const fn claimed(&self, endpoint: Endpoint) -> bool {
        self.open & endpoint.mask() != 0
    }
    /// Does the controller own access to the element?
    pub const fn routed(&self) -> bool {
        self.routed
    }
    /// Reset that must complete before normal operation.
    pub const fn resetting(&self) -> Option<Endpoint> {
        self.resetting
    }
    fn idle(&self) -> Result<(), Error> {
        if let Some(side) = self.resetting {
            return Err(Error::Reset(side));
        }
        Ok(())
    }
    /// Hold power while binding or recovering an endpoint. Idempotent.
    pub fn claim(&mut self, endpoint: Endpoint) -> Result<(), Error> {
        self.idle()?;
        if endpoint == Endpoint::Element && self.routed {
            return Err(Error::Busy);
        }
        self.open |= endpoint.mask();
        Ok(())
    }
    /// Check ownership before a normal transfer.
    pub fn check(&self, endpoint: Endpoint) -> Result<(), Error> {
        self.idle()?;
        if !self.claimed(endpoint) {
            return Err(Error::Closed);
        }
        Ok(())
    }
    /// Reserve the element for off-host access before enabling a route.
    /// Clear only after the route and all in-flight work have stopped.
    pub fn route(&mut self, active: bool) -> Result<(), Error> {
        self.check(Endpoint::Controller)?;
        if active && self.claimed(Endpoint::Element) {
            return Err(Error::Busy);
        }
        self.routed = active;
        Ok(())
    }
    /// Determine whether shared power must remain on after stopping the
    /// interface. Keep this owner through the hardware shutdown.
    pub fn retain(&self, endpoint: Endpoint) -> Result<bool, Error> {
        self.check(endpoint)?;
        if self.routed {
            return Err(Error::Busy);
        }
        Ok(self.open & !endpoint.mask() != 0)
    }
    /// Return a claim after verified shutdown. The result is the remaining
    /// shared supply vote, with the same meaning as [`Self::powered`].
    pub fn release(&mut self, endpoint: Endpoint) -> Result<bool, Error> {
        let retain = self.retain(endpoint)?;
        self.open &= !endpoint.mask();
        Ok(retain)
    }
    /// Reserve a reset sequence. Retry after recovering any affected bus
    /// and pins. Resetting the package invalidates all sessions in the
    /// affected domain.
    pub fn reset(&mut self, endpoint: Endpoint) -> Result<Reset<'_>, Error> {
        if self.resetting != Some(endpoint) {
            let other = self.retain(endpoint)?;
            if other && self.domains == Domains::Shared {
                return Err(Error::Busy);
            }
            self.resetting = Some(endpoint);
        }
        Ok(Reset(self))
    }
}
/// Exclusive reset in progress. Dropping this value leaves the
/// unfinished operation recorded in the package.
#[must_use]
pub struct Reset<'a>(&'a mut Package);
impl Reset<'_> {
    /// The pins and hardware have completed the reset sequence.
    pub fn complete(self) {
        self.0.resetting = None;
    }
}
#[cfg(kani)]
mod proofs;
