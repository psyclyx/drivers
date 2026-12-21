//! Connector leakage measurement. linux: smblib_rsbux_low,
//! smblib_lpd_launch_ra_open_work, smblib_lpd_ra_open_work,
//! smblib_src_lpd and smblib_lpd_recheck_timer.
use super::{Cause, State};
use crate::{
    Controller, Error, Fault, Invalid, Partner, Result, Role,
    error::bus,
    io::{adc as conversion, checked, expect},
    regs::{CCOUT, CRUDE_SENSOR, OTG, RT_STS, SBU_CFG, TYPE_C_MODE},
    secondary::combine,
};
use adc::Voltage;
use core::{
    num::{NonZeroU8, NonZeroU32},
    time::Duration,
};
use hw::{
    Diag, Instant, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::delay,
};
use spmi::Spmi;
/// Analog settling and recheck delays.
#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// Host scheduling delay after a floating CC interrupt.
    pub floating: Duration,
    /// Rp settling time with VBUS off.
    pub rp: Duration,
    /// Settle before sampling each SBU pin.
    pub settle: Duration,
    /// Earliest new observation after confirming leakage.
    pub recheck: Duration,
}
impl Timing {
    /// linux: smblib_lpd_ra_open_work and smblib_rsbux_low.
    pub const LINUX: Self = Self {
        floating: ms(300),
        rp: us(1500),
        settle: ms(5),
        recheck: ms(60000),
    };
}
/// SBU leakage test using the PMIC current source and a calibrated ADC.
#[derive(Clone, Copy, Debug)]
pub struct Scan<C> {
    /// Shared SBU input.
    pub channel: C,
    /// Minimum permitted sense voltage at the configured current.
    pub dry_uv: NonZeroU32,
    /// Number of observations per pin. Any low result inhibits the port.
    pub samples: NonZeroU8,
    /// Timing from the host's hardware description.
    pub timing: Timing,
}
/// Minimum observed voltage in microvolts on each pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Moisture {
    /// First pin.
    pub first: u32,
    /// Second pin, skipped if the first already showed leakage.
    pub second: Option<u32>,
    /// Recheck at or after this time if either reading was low.
    pub recheck: Option<Instant>,
}
impl Controller {
    /// Earliest new test after a low reading. The external alarm owner
    /// schedules and serializes the worker relative to PD role changes.
    pub const fn recheck(&self) -> Option<Instant> {
        self.protection.retry
    }
    pub(super) async fn restore_sbu<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let Some(crude) = self.protection.sensor else {
            return Ok(());
        };
        let p = self.cfg.pages.typec;
        let off = checked(b, h, p, SBU_CFG, 255, 0).await;
        let restore = checked(b, h, p, CRUDE_SENSOR, 3, crude).await;
        combine(off, restore)?;
        self.protection.sensor = None;
        Ok(())
    }
    async fn disconnected<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let p = self.active()?;
        let rt = p.usb.byte(b, h, RT_STS).await.map_err(bus)?;
        if rt & 0x3f != 0 {
            return Err(Fault::Input(rt).into());
        }
        expect(b, h, p.dcdc, OTG, 1, 0).await?;
        expect(b, h, p.typec, CCOUT, 1, 0).await?;
        if !matches!(
            self.port(b, h).await?.partner,
            Partner::Detached | Partner::Debouncing | Partner::Debug
        ) {
            return Err(Invalid::Port.into());
        }
        Ok(())
    }
    async fn scan<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, A: Voltage<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        scan: Scan<A::Channel>,
    ) -> Result<Moisture> {
        let cc = self.cfg.pages.typec;
        // Select Rp solely to enable the analog test. Boost remains off.
        checked(b, h, cc, TYPE_C_MODE, 31, Role::Source.bits()).await?;
        delay(h, scan.timing.rp).await;
        checked(b, h, cc, CRUDE_SENSOR, 3, 0).await?;
        let mut values = [0; 2];
        for (i, source) in [4, 1].into_iter().enumerate() {
            self.disconnected(b, h).await?;
            checked(b, h, cc, SBU_CFG, 255, source).await?;
            delay(h, scan.timing.settle).await;
            let s = adc::measure(adc, b, h, scan.channel, scan.samples)
                .await
                .map_err(conversion)?;
            values[i] = s.min;
            if s.min < scan.dry_uv.get() {
                return Ok(Moisture {
                    first: values[0],
                    second: (i == 1).then_some(values[1]),
                    recheck: Some(h.now().saturating_add(scan.timing.recheck)),
                });
            }
        }
        self.disconnected(b, h).await?;
        Ok(Moisture {
            first: values[0],
            second: Some(values[1]),
            recheck: None,
        })
    }
    /// Check leakage with no VBUS, data, accessory or alternate mode in
    /// use. First block the port using [`Self::protect`]. Restore sink-only
    /// mode and both analog controls after every attempt. Cancellation
    /// requires [`Self::protect`] again to finish that restoration.
    /// A dry observation allows the normal cooldown and detach checks.
    pub async fn moisture<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, A: Voltage<B> + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        scan: Scan<A::Channel>,
    ) -> Result<Moisture> {
        if self.protection.state != State::Blocked
            || self.protection.retry.is_some_and(|t| t > h.now())
        {
            return Err(Invalid::State.into());
        }
        self.isolated(b, h).await?;
        self.disconnected(b, h).await?;
        let cc = self.cfg.pages.typec;
        expect(b, h, cc, SBU_CFG, 255, 0).await?;
        let crude = cc.byte(b, h, CRUDE_SENSOR).await.map_err(bus)?;
        enter(h, &mut self.protection.state, State::Sampling);
        self.protection.sensor = Some(crude);
        self.protection.wet = true;
        let result = self.scan(b, h, adc, scan).await;
        let previous = self.protection.cause.unwrap_or(Cause::Water);
        let restore = self.protect(b, h, previous).await;
        if result != Err(Error::Gone) {
            restore?;
        }
        let measurement = result?;
        self.protection.retry = measurement.recheck;
        self.protection.wet = measurement.recheck.is_some();
        if self.protection.wet {
            self.protection.cause = Some(Cause::Water);
        }
        Ok(measurement)
    }
}
