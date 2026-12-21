//! Timed flash and pre-flash. linux: wled_flash_setup and wled_flash_set_fsc.
use crate::{
    Battery, Controller, Error, Fault, Invalid, Light, Result, State, Unsupported,
    ctrl::{field, latch},
    error::bus,
    regs::{
        CLEAR, FLASH_BRIGHT, FLASH_CTL, FLASH_FSC, FLASH_SINKS, FLASH_SYNC, FSC_SYNC, HEADROOM,
        PRE_BRIGHT, PRE_SYNC, STEP, TIMER,
    },
};
use hw::{Diag, Sleep, lifecycle::enter};
use spmi::Spmi;

impl Controller {
    pub(crate) async fn setup_flash<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let Some(f) = self.cfg.flash else {
            return Ok(());
        };
        let c = self.cfg.control;
        c.write(b, h, HEADROOM, &[15]).await.map_err(bus)?;
        for (level, sync) in [(PRE_BRIGHT, PRE_SYNC), (FLASH_BRIGHT, FLASH_SYNC)] {
            c.write(b, h, level, &[255]).await.map_err(bus)?;
            latch(c, b, h, sync, 1).await?;
        }
        // Bits 7 and 3 disable the respective hardware timers.
        field(self.cfg.sink, b, h, TIMER, 0xff, f.timers()?).await
    }
    pub(crate) async fn clear<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let s = self.cfg.sink;
        s.write(b, h, FLASH_CTL, &[0]).await.map_err(bus)?;
        s.write(b, h, CLEAR, &[1]).await.map_err(bus)?;
        if s.byte(b, h, FLASH_CTL).await.map_err(bus)? & 0xc0 != 0 {
            return Err(Error::Device(Fault::Latch(FLASH_CTL)));
        }
        self.light = None;
        Ok(())
    }
    /// Last issued output enable. Read the interrupt status on hardware
    /// timer expiry and clear with `flash_off` before another pulse.
    pub const fn light(&self) -> Option<Light> {
        self.light
    }
    /// Derive the usable total current with the current active string mask.
    pub fn available(&self, light: Light, battery: Battery) -> Result<u16> {
        let f = self
            .cfg
            .flash
            .ok_or(Error::Unsupported(Unsupported::Flash))?;
        let n = self.good.count_ones() as u8;
        Ok(battery.budget(f.leds, n, f.profile(light).ma))
    }
    async fn pulse<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        light: Light,
        step: u8,
        current: u8,
    ) -> Result<()> {
        let s = self.cfg.sink;
        // A stale reset image must not supply more enabled strings or
        // disable a safety timer underneath a caller's current budget.
        let timer = self
            .cfg
            .flash
            .ok_or(Error::Unsupported(Unsupported::Flash))?
            .timers()?;
        if s.byte(b, h, TIMER).await.map_err(bus)? != timer {
            return Err(Error::Device(Fault::Latch(TIMER)));
        }
        if s.byte(b, h, FLASH_SINKS).await.map_err(bus)? >> 4 != self.good {
            return Err(Error::Device(Fault::Latch(FLASH_SINKS)));
        }
        field(self.cfg.control, b, h, STEP, 7, step).await?;
        field(s, b, h, FLASH_FSC, 15, current).await?;
        latch(s, b, h, FSC_SYNC, 1).await?;
        s.write(b, h, CLEAR, &[0]).await.map_err(bus)?;
        s.write(
            b,
            h,
            FLASH_CTL,
            &[match light {
                Light::Torch => 64,
                Light::Flash => 128,
            }],
        )
        .await
        .map_err(bus)?;
        self.light = Some(light);
        Ok(())
    }
    /// Start one hardware-timed pulse within the caller's current budget
    /// and the measured supply limit. Return total mA rounded down to a
    /// representable setting. A sub-step request is rejected.
    pub async fn flash<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        light: Light,
        ma: u16,
        supply: Battery,
    ) -> Result<u16> {
        self.running()?;
        if self.light.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        let limit = self.available(light, supply)?;
        let step = self
            .cfg
            .flash
            .ok_or(Error::Unsupported(Unsupported::Flash))?
            .profile(light)
            .step_us
            / 50
            - 1;
        let unit = 5 * self.good.count_ones() as u16;
        if ma < unit || unit == 0 || ma > limit {
            return Err(Error::Invalid(Invalid::Level));
        }
        let code = ma / unit;
        enter(h, &mut self.state, State::Busy);
        let r = self.pulse(b, h, light, step as u8, code as u8).await;
        self.finish(b, h, r).await?;
        Ok(code * unit)
    }
    /// Cancel a pulse or acknowledge the hardware safety timer.
    pub async fn flash_off<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.running()?;
        enter(h, &mut self.state, State::Busy);
        let r = self.clear(b, h).await;
        self.finish(b, h, r).await
    }
}
