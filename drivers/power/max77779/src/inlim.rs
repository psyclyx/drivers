//! WCIN soft current limiter and its enable GPIO.
//! linux: max77779_wcin_inlim_work, max77779_inlim_irq_en and
//! max77779_gpio_set.
//!
//! Bind a [`Window`] to one wireless buck route. Drive the virtual
//! enable pin after the receiver is online. Call [`Port::service`]
//! on INLIM and at [`Window::next`], supplying the current interrupt
//! snapshot. Do not clear INLIM independently while this owner is
//! active. Drive low before changing routes. This releases the vote
//! without raising current. Reapply the negotiated policy explicitly.
//! Stop the router after an interrupted current change.
use crate::{
    Error, Input, Invalid, Result,
    charger::{MASK, input},
    paths::{Route, Router},
    protection::WirelessLimit,
};
use hw::{Diag, Instant, Sleep};
use i2c::I2c;
/// Owned bit in CHG_INT, CHG_INT_MASK and CHG_INT_OK.
pub const INLIM: u16 = 1 << 2;

#[derive(Clone, Copy)]
struct Session {
    expected: Route,
    next: Instant,
    previous: u32,
    ceiling: u32,
    limited: bool,
    rearm: bool,
}

/// Per-controller vote and pacing state.
pub struct Window {
    cfg: WirelessLimit,
    session: Option<Session>,
}
impl Window {
    /// The step must span at least one WCIN code.
    pub fn new(cfg: WirelessLimit) -> Result<Self> {
        if cfg.period.is_zero() || cfg.step_ua < 25_000 || input(cfg.ceiling_ua).is_none() {
            return Err(Invalid::Limits.into());
        }
        Ok(Self { cfg, session: None })
    }
    /// Next time a soft-limit measurement can be applied.
    pub fn next(&self) -> Option<Instant> {
        self.session.map(|s| s.next)
    }
    /// The current vote was committed but its interrupt mask needs
    /// verification. Retry [`Port::service`] before waiting for a timer.
    pub fn needs_rearm(&self) -> bool {
        self.session.is_some_and(|s| s.rearm)
    }
    /// Last applied vote. The hardware rounds down.
    pub fn vote(&self) -> Option<u32> {
        self.session.map(|s| s.previous).filter(|&v| v != 0)
    }
    /// Bind the same route owner to handle an interrupt or an enable change.
    pub fn port<'a, P>(&'a mut self, router: &'a mut Router<P>) -> Port<'a, P> {
        Port {
            window: self,
            router,
        }
    }
}
/// Pin zero and its service routine, serialized with other charger operations.
pub struct Port<'a, P> {
    window: &'a mut Window,
    router: &'a mut Router<P>,
}
impl<P: Copy + Eq> Port<'_, P> {
    async fn mask<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.router
            .charger()
            .checked(b, h, MASK, INLIM as u8, if on { INLIM as u8 } else { 0 })
            .await
    }
    /// Service an edge or a timer expiry. Return `Some` after an ADC
    /// read and confirmed change, or `None` if waiting for the timer.
    pub async fn service<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pending: u16,
    ) -> Result<Option<u32>> {
        let mut s = self.window.session.ok_or(Invalid::State)?;
        if self.router.route() != Some(s.expected) {
            return Err(Invalid::Route.into());
        }
        if pending & INLIM != 0 {
            self.mask(b, h, true).await?;
            let status = self.router.charger().status(b, h).await?;
            s.limited = status.ok & INLIM as u8 == 0;
            s.rearm = false;
            self.window.session = Some(s);
            self.router.ack(b, h, INLIM).await?;
        } else if s.rearm {
            // The vote was committed, but an interrupted mask update
            // must finish even if the next ADC sample is not due.
            self.mask(b, h, false).await?;
            s.rearm = false;
            self.window.session = Some(s);
        }
        if h.now() < s.next {
            return Ok(None);
        }
        let sample = self.router.charger().measurements(b, h).await?;
        let cap = self
            .window
            .cfg
            .vote(s.previous, sample.wireless_ua, s.limited)
            .clamp(100_000, s.ceiling);
        self.router.wireless_current(b, h, cap).await?;
        s.expected = self.router.route().ok_or(Invalid::State)?;
        s.previous = cap;
        s.limited = false;
        s.next = h.now() + self.window.cfg.period;
        s.rearm = true;
        self.window.session = Some(s);
        self.mask(b, h, false).await?;
        s.rearm = false;
        self.window.session = Some(s);
        Ok(Some(cap))
    }
}
impl<B: I2c + ?Sized, P: Copy + Eq> gpio::Output<B> for Port<'_, P> {
    type Pin = ();
    type Error = Error;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        (): (),
        on: bool,
    ) -> Result<()> {
        if !on {
            self.mask(b, h, true).await?;
            self.window.session = None;
            return Ok(());
        }
        let route = self.router.route().ok_or(Invalid::State)?;
        if let Some(session) = self.window.session {
            return if route == session.expected {
                Ok(())
            } else {
                Err(Invalid::Route.into())
            };
        }
        let Route::Buck(buck) = route else {
            return Err(Invalid::Route.into());
        };
        if buck.limits.input != Input::Wireless {
            return Err(Invalid::Route.into());
        }
        self.mask(b, h, true).await?;
        self.window.session = Some(Session {
            expected: route,
            next: h.now(),
            previous: 0,
            ceiling: buck.limits.input_ua.min(self.window.cfg.ceiling_ua),
            limited: false,
            rearm: false,
        });
        Ok(())
    }
}
