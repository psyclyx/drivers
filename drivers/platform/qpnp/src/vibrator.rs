//! PM7250B LDO motor. linux: leds-qpnp-vibrator-ldo.c.
//! Use the configured maximum operating voltage without overdrive.
use crate::{Error, Fault, Invalid, Result, Timeouts, Wait, error::bus, wire};
use hw::{Diag, Instant, Sleep, time::ms, wait::Paced};
use spmi::{Peripheral, Spmi};

/// A single LDO and its motor limit.
pub struct Vibrator {
    page: Peripheral,
    max_uv: u32,
    timeouts: Timeouts,
    deadline: Option<Instant>,
}
impl Vibrator {
    /// Motor limit from the qcom,vib-ldo-volt-uv property.
    pub const fn new(page: Peripheral, max_uv: u32, timeouts: Timeouts) -> Self {
        Self {
            page,
            max_uv,
            timeouts,
            deadline: None,
        }
    }
    /// When the worker must turn off the LDO.
    pub const fn deadline(&self) -> Option<Instant> {
        self.deadline
    }
    /// Program voltage and enable. Arm the caller's stop timer with
    /// the returned instant. A retrigger extends the deadline only after
    /// VREG_READY. After cancellation or a failed cleanup call stop.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        uv: u32,
        play_ms: u16,
    ) -> Result<Instant> {
        let mv = wire::ldo(uv)
            .filter(|&v| u32::from(v) * 1000 <= self.max_uv)
            .ok_or(Error::Invalid(Invalid::Drive))?;
        let start = h.now();
        let duration = ms(play_ms.into());
        let until = start + duration;
        if !(50..=15_000).contains(&play_ms)
            || !self.timeouts.vreg.is_paced()
            || until.since(start) != duration
        {
            return Err(Error::Invalid(Invalid::Drive));
        }
        self.deadline = Some(self.deadline.map_or(until, |old| old.min(until)));
        if let Err(e) = self.enable(b, h, mv, until).await {
            if e != Error::Gone {
                self.stop(b, h).await?;
            }
            return Err(e);
        }
        self.deadline = Some(until);
        Ok(until)
    }
    async fn enable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mv: u16,
        until: Instant,
    ) -> Result<()> {
        self.page
            .write(b, h, 0x40, &mv.to_le_bytes())
            .await
            .map_err(bus)?;
        let mut readback = [0; 2];
        self.page
            .read(b, h, 0x40, &mut readback)
            .await
            .map_err(bus)?;
        if u16::from_le_bytes(readback) != mv {
            return Err(Fault::Motor(0x40).into());
        }
        if h.now() >= until {
            return Err(Fault::Expired.into());
        }
        // This read can itself sleep past the deadline. Recheck between
        // the read and the write before energizing an idle LDO.
        let enable = self.page.byte(b, h, 0x46).await.map_err(bus)?;
        if h.now() >= until {
            return Err(Fault::Expired.into());
        }
        if enable & 0x80 == 0 {
            self.page
                .write(b, h, 0x46, &[enable | 0x80])
                .await
                .map_err(bus)?;
            if self.page.byte(b, h, 0x46).await.map_err(bus)? & 0x80 == 0 {
                return Err(Fault::Motor(0x46).into());
            }
        }
        let mut wait = Paced::start(h, Wait::Vreg, self.timeouts.vreg);
        loop {
            let status = self.page.byte(b, h, 8).await.map_err(bus)?;
            if h.now() >= until {
                return Err(Fault::Expired.into());
            }
            if status & 0x80 != 0 {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(status).await?;
        }
    }
    /// Handle a timer in the worker. Stale or early timers do no I/O.
    /// Returns true when this call disabled the motor.
    pub async fn service<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        if self.deadline.is_some_and(|until| h.now() >= until) {
            self.stop(b, h).await?;
            return Ok(true);
        }
        Ok(false)
    }
    /// Disable on cancellation or suspend. Only release the timer
    /// obligation after the PMIC confirms that the LDO is off.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !self
            .page
            .update_checked(b, h, 0x46, 0x80, 0)
            .await
            .map_err(bus)?
        {
            return Err(Fault::Motor(0x46).into());
        }
        self.deadline = None;
        Ok(())
    }
}
