//! Synchronized CM4 updates. Linux `gs_panel_wait_for_cmd_tx_window`,
//! `gs_dsi_cmd_align` and the extra DBV frame in
//! `gs_panel_connector_funcs.c`.
use super::{BAD, Controller, State};
use crate::{Error, Invalid, Result, Settings, Wait, sync::Presentation};
use dsi::Dsi;
use hw::{Diag, Instant, Sleep, lifecycle::enter, wait};

impl Controller {
    /// Schedule an asynchronous brightness change relative to the
    /// expected presentation. Keep the timeline and mode stable during
    /// the wait. Cancellation before the wait ends leaves the panel
    /// untouched.
    pub async fn brightness_at<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
        present: Presentation,
    ) -> Result<()> {
        let mut s = self.active()?;
        if s.brightness == level {
            return Ok(());
        }
        s.brightness = level;
        let delay = present.delay(s, h.now(), self.cfg.timeouts.command)?;
        wait::delay(h, delay).await;
        self.update(b, h, s).await
    }

    /// Wait for the low portion of a measured TE, then update the drive
    /// settings. Supply the newest rising edge on each poll. Return
    /// `None` when the IRQ consumer has no timestamp. A stale edge is
    /// never extrapolated across a suspended display.
    ///
    /// Keep the link and raster unchanged. Use [`Self::update`] with
    /// external synchronization for resolution changes or entry and exit
    /// from ambient mode. A brightness or HBM change waits for another
    /// TE. If that wait times out or is cancelled, [`State::Settling`]
    /// retains the applied settings. Resume with [`Self::settle`] or
    /// retry this operation with identical settings.
    pub async fn update_on_te<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        next: Settings,
        mut edge: impl FnMut() -> Result<Option<Instant>>,
    ) -> Result<()> {
        next.validate()?;
        if self.state == State::Settling && self.current == Some(next) {
            return self.settle(h, edge).await;
        }
        let old = self.active()?;
        if old == next {
            return Ok(());
        }
        if old.mode != next.mode {
            return Err(Error::Invalid(Invalid::Mode));
        }
        let timing = self.cfg.timeouts;
        let w = old.command_window(timing.margin)?;
        wait::until(h, Wait::Command, timing.te, || match edge() {
            Ok(Some(t)) if w.contains(t, h.now()) => Some(Ok(())),
            Ok(_) => None,
            Err(e) => Some(Err(e)),
        })
        .await??;
        self.update(b, h, next).await?;
        if old.brightness != next.brightness || old.features.hbm != next.features.hbm {
            self.last_light = h.now();
            enter(h, &mut self.state, State::Settling);
            self.settle(h, edge).await?;
        }
        Ok(())
    }

    /// Confirm a new TE after issuing a synchronized backlight update.
    /// A timeout or unavailable timestamp leaves the update pending.
    /// A caller can also isolate and reset the panel if TE never resumes.
    pub async fn settle<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mut edge: impl FnMut() -> Result<Option<Instant>>,
    ) -> Result<()> {
        if self.state != State::Settling {
            return Err(BAD);
        }
        let s = self.current.ok_or(BAD)?;
        wait::until(h, Wait::Backlight, self.cfg.timeouts.te, || match edge() {
            Ok(Some(t)) if t > self.last_light && t <= h.now() => Some(Ok(())),
            Ok(_) => None,
            Err(e) => Some(Err(e)),
        })
        .await??;
        self.commit_state(h, s, Ok(()))
    }
}
