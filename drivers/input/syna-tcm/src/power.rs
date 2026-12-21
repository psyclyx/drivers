//! TouchComm panel operations for [`touch::power::Session`].
//!
//! Keep the controller and policy across power transitions. The caller
//! may rebuild [`Panel`] around fresh scratch storage on each entry. A
//! hub can receive low-power gestures after ownership is transferred.
//! For local gesture delivery use [`touch::power::Session::suspend_wake`]
//! with [`Sensing::Gesture`]. A
//! local platform requiring full power removal should stop the session
//! and start from a hardware reset on resume.

use crate::{
    Controller, Endpoint, Error, Fault, Invalid, Result, Setting, State,
    dynamic::{Field, Wake},
};
use core::time::Duration;
use hw::{Diag, Sleep};
use touch::power::{Error as Failure, Platform};

/// How to start from a powered panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cold {
    /// Pulse a dedicated hardware reset, then probe the wire.
    Reset,
    /// Adopt a bus already reset by the host. I²C requires a pending
    /// startup report.
    Detect,
    /// Continue from an earlier [`Controller::identify`] or a successful
    /// firmware update in a prepared session.
    Prepared,
}
/// INT2 reset at suspend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reset {
    /// Pulse an external reset and require a fresh identify report.
    Hardware,
    /// Issue CMD_RESET with an initial response delay.
    Software(Duration),
}
/// Controller behavior across a powered sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sensing {
    /// Enter deep sleep. Rezero after wake.
    Standard,
    /// Reset and hand off the panel to an independent controller.
    /// Clear any wake gesture state on return.
    Int2(Reset),
    /// Select low-power sensing, leaving the panel awake.
    Gesture(Wake),
}
/// Boot and sleep behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Power-up selection.
    pub cold: Cold,
    /// Powered suspend behavior.
    pub sensing: Sensing,
    /// Additional attempts to obtain a valid identify after hardware
    /// reset. Never repeat a failed software reset automatically.
    pub reset_retries: u8,
}
impl Policy {
    /// Dedicated reset, ordinary deep sleep and rezero.
    pub const STANDARD: Self = Self {
        cold: Cold::Reset,
        sensing: Sensing::Standard,
        reset_retries: 0,
    };
    /// linux: syna_tcm2.c syna_dev_suspend uses three reset attempts.
    pub const INT2: Self = Self {
        cold: Cold::Reset,
        sensing: Sensing::Int2(Reset::Hardware),
        reset_retries: 2,
    };
}

/// Borrowed power worker. Active parameters are restored after every
/// successful start and wake, in the supplied order.
pub struct Panel<'a, E = spi::Client> {
    controller: &'a mut Controller<E>,
    buf: &'a mut [u8],
    active: &'a [Setting],
    policy: Policy,
}

impl<'a, E> Panel<'a, E> {
    /// Validate the buffer before making electrical changes.
    pub fn new(
        controller: &'a mut Controller<E>,
        buf: &'a mut [u8],
        active: &'a [Setting],
        policy: Policy,
    ) -> Result<Self> {
        if buf.len() < crate::ctrl::SCRATCH {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            controller,
            buf,
            active,
            policy,
        })
    }
    async fn restore<B: ?Sized, H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<()>
    where
        E: Endpoint<B>,
    {
        self.controller.restore(b, h, self.buf, self.active).await
    }
    async fn reset<B: ?Sized, H: Sleep + Diag + ?Sized, P: Platform + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: &mut P,
        reset: Reset,
    ) -> core::result::Result<(), Failure<Error, P::Error>>
    where
        E: Endpoint<B>,
    {
        let c = &mut *self.controller;
        let previous = c.identity().ok_or(Failure::State)?;
        let next = match reset {
            Reset::Software(initial) => c
                .software_reset(b, h, self.buf, initial)
                .await
                .map_err(Failure::Panel)?,
            Reset::Hardware => {
                let mut remaining = self.policy.reset_retries;
                loop {
                    p.reset(h).await.map_err(Failure::Platform)?;
                    match c.after_reset(b, h, self.buf).await {
                        Ok(id) => break id,
                        Err(Error::Device(
                            Fault::Status(_) | Fault::Packet | Fault::Crc | Fault::Sequence,
                        )) if remaining > 0 => remaining -= 1,
                        Err(error) => return Err(Failure::Panel(error)),
                    }
                }
            }
        };
        if next.part != previous.part {
            return Err(Failure::Panel(Fault::Identity.into()));
        }
        c.run(b, h, self.buf).await.map_err(Failure::Panel)?;
        Ok(())
    }

    // linux: syna_tcm2.c syna_dev_enter_normal_sensing.
    async fn wake<B: ?Sized, H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<()>
    where
        E: Endpoint<B>,
    {
        let c = &mut *self.controller;
        let previous = c.identity().ok_or(Invalid::State)?;
        match self.policy.sensing {
            Sensing::Gesture(_) => c.restore(b, h, self.buf, &Wake::DISABLE).await?,
            Sensing::Standard => c.wake(b, h, self.buf).await?,
            Sensing::Int2(_) => {
                c.change(b, h, self.buf, 0x2d, &[]).await?;
                if c.parameter(b, h, self.buf, Field::Gestures).await? != 0 {
                    c.configure(b, h, self.buf, Setting::Gestures(false))
                        .await?;
                }
            }
        }
        let info = c.refresh(b, h, self.buf).await?;
        if info.part != previous.part {
            return Err(Fault::Identity.into());
        }
        Ok(())
    }
}

impl<E: Endpoint<B>, B: ?Sized> touch::power::Panel<B> for Panel<'_, E> {
    type Error = Error;

    async fn start<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: &mut P,
    ) -> core::result::Result<(), Failure<Error, P::Error>> {
        let c = &mut *self.controller;
        match self.policy.cold {
            Cold::Reset | Cold::Detect => {
                if self.policy.cold == Cold::Reset {
                    p.reset(h).await.map_err(Failure::Platform)?;
                }
                c.start(b, h, self.buf).await.map_err(Failure::Panel)?;
            }
            Cold::Prepared => match c.state() {
                State::Identified => {
                    c.run(b, h, self.buf).await.map_err(Failure::Panel)?;
                }
                State::Running => (),
                _ => return Err(Failure::State),
            },
        }
        self.restore(b, h).await.map_err(Failure::Panel)
    }
    async fn suspend<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: &mut P,
    ) -> core::result::Result<(), Failure<Error, P::Error>> {
        if self.controller.state() != State::Running {
            return Err(Failure::State);
        }
        match self.policy.sensing {
            Sensing::Gesture(mode) => {
                return self
                    .controller
                    .restore(b, h, self.buf, &mode.settings())
                    .await
                    .map_err(Failure::Panel);
            }
            Sensing::Int2(reset) => self.reset(b, h, p, reset).await?,
            Sensing::Standard => (),
        }
        // On an explicit sleep rejection, use one fresh hardware reset
        // before a single retry. A bus failure needs host recovery.
        match self.controller.sleep(b, h, self.buf).await {
            Err(Error::Device(Fault::Status(_)))
                if matches!(self.policy.sensing, Sensing::Int2(Reset::Hardware)) =>
            {
                self.reset(b, h, p, Reset::Hardware).await?;
                self.controller
                    .sleep(b, h, self.buf)
                    .await
                    .map_err(Failure::Panel)
            }
            r => r.map_err(Failure::Panel),
        }
    }
    async fn resume<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: &mut P,
    ) -> core::result::Result<(), Failure<Error, P::Error>> {
        if let Err(e) = self.wake(b, h).await {
            if !matches!(self.policy.sensing, Sensing::Int2(Reset::Hardware))
                || !matches!(e, Error::Device(Fault::Status(_) | Fault::Reset))
            {
                return Err(Failure::Panel(e));
            }
            self.reset(b, h, p, Reset::Hardware).await?;
        }
        self.restore(b, h).await.map_err(Failure::Panel)
    }
}
