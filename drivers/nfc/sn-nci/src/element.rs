//! Embedded secure element: power, cold reset and reset protection.
//!
//! The element hangs on the same VEN, and the NFC controller resets it on
//! request. Applications reach it through NCI or its own bus, which
//! belong to other drivers.
//!
//! linux: ese_cold_reset.c nfc_ese_pwr, ese_cold_reset_ioctl.
use crate::{
    Controller, Invalid, Io, Result, State, Wait,
    ctrl::{Exchange, command},
};
use gpio::Gpio;
use hw::{Diag, Sleep, error::BusError};
use i2c::I2c;
use nci::Packet;

/// Proprietary group 0xf. linux: COLD_RESET_OID.
pub const RESET: u16 = 0xf1e;
/// linux: COLD_RESET_PROT_OID.
pub const PROTECT: u16 = 0xf1f;

/// Who asks for an element operation. Protection set by one origin binds
/// the others. linux: ese_cold_reset_origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Origin {
    /// The element's own service.
    Element = 0,
    /// The NFC service.
    Nfc = 1,
    /// Anyone else.
    Other = 0x20,
}

/// May `origin` reset the element or change its protection?
#[must_use]
pub const fn permits(guard: Option<Origin>, origin: Origin) -> bool {
    match guard {
        Some(owner) => owner as u8 == origin as u8,
        None => true,
    }
}

impl<P: Copy> Controller<P> {
    /// Origin holding the reset protection. The controller chip enforces
    /// it too.
    #[must_use]
    pub const fn guard(&self) -> Option<Origin> {
        self.guard
    }
    /// Claim VEN for the element. linux: ESE_POWER_ON.
    pub async fn element_on<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if matches!(self.state, State::Download | State::Switching) {
            return Err(Invalid::State.into());
        }
        self.element = true;
        self.ven(io, true).await
    }
    /// Drop the element's claim. VEN falls only if NFC is off too.
    /// linux: ESE_POWER_OFF.
    pub async fn element_off<B, G, H>(&mut self, io: &mut Io<'_, B, G, H>) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if self.element && self.state == State::Off {
            self.ven(io, false).await?;
        }
        self.element = false;
        Ok(())
    }
    async fn element_command<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        origin: Origin,
        opcode: u16,
        payload: &[u8],
        notify: &mut impl FnMut(Packet<'_>),
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        let powered = match self.state {
            State::Running | State::Idle => true,
            State::Off => self.element,
            _ => false,
        };
        if !powered {
            return Err(Invalid::State.into());
        }
        self.whole()?;
        if !permits(self.guard, origin) {
            return Err(Invalid::Protected.into());
        }
        let t = self.config.timeouts;
        let how = Exchange {
            retries: self.config.retries.command,
            what: Wait::Element,
            bound: if self.state == State::Running {
                t.response
            } else {
                t.element
            },
        };
        self.exchange(io, command(opcode, payload), how, notify)
            .await?;
        Ok(())
    }
    /// Cold reset the element through the NFC controller, which must be
    /// powered by either user. Other packets go to `notify`.
    /// linux: ESE_COLD_RESET_DO.
    pub async fn element_reset<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        origin: Origin,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.element_command(io, origin, RESET, &[], &mut notify)
            .await
    }
    /// Turn reset protection on or off. The record follows the chip's
    /// positive answer only. Enabling twice from one origin does nothing.
    /// linux: ESE_COLD_RESET_PROTECT_EN, ESE_COLD_RESET_PROTECT_DIS.
    pub async fn element_protect<B, G, H>(
        &mut self,
        io: &mut Io<'_, B, G, H>,
        origin: Origin,
        on: bool,
        mut notify: impl FnMut(Packet<'_>),
    ) -> Result<()>
    where
        B: I2c + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        self.open_world()?;
        if on && self.guard == Some(origin) {
            return Ok(());
        }
        self.element_command(io, origin, PROTECT, &[u8::from(on)], &mut notify)
            .await?;
        self.guard = on.then_some(origin);
        Ok(())
    }
}
