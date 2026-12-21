//! Charger protection and bounded current changes.
//! linux: max77779_charger.c, max77779_chg_prot, max77779_cop_config,
//! max77779_set_charger_current_max_ua and max77779_wcin_inlim_work.
use crate::{
    Charger, Error, Fault, Invalid, Result,
    charger::{BUCK, CHARGE, CURRENT, ChargeState, SELECT, current},
    error::bus,
};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait::delay};
use i2c::I2c;
const COP_CTRL: u8 = 0x20;
const COP_DEBOUNCE: u8 = 0x21;
const COP_WARN_L: u8 = 0x22;
const COP_LIMIT_L: u8 = 0x24;
const CNFG_03: u8 = 0xbf;
const CNFG_06: u8 = 0xc2;
const CHGPROT: u8 = 0x0c;
const CNFG_15: u8 = 0xcb;

/// Charge current transition timing.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Wait around a change to the COP warning.
    pub debounce: Duration,
}

impl Timeouts {
    /// linux: MAX77779_COP_MIN_DEBOUNCE_TIME_MS.
    pub const LINUX: Self = Self { debounce: ms(16) };
}
/// COP uses the voltage across a 2 mΩ sense element. Round down
/// to a whole microvolt without overflowing the intermediate product.
pub fn cop(ua: u32) -> Result<u16> {
    u16::try_from(ua / 500)
        .ok()
        .filter(|&v| v != 0)
        .ok_or(Error::Invalid(Invalid::Limits))
}
/// 105 percent warning threshold for a negotiated charge current.
pub fn warning(ua: u32) -> Result<u16> {
    current(ua).ok_or(Error::Invalid(Invalid::Limits))?;
    cop(ua * 105 / 100)
}
/// Encode the top-off timer in 600-second intervals and the cutoff in mA.
pub const fn topoff(ma: u16, seconds: u16) -> Option<u8> {
    if ma < 150 || ma > 500 || seconds > 4200 {
        return None;
    }
    Some(((seconds / 600) as u8) << 3 | ((ma - 150) / 50) as u8)
}
/// Battery charge overcurrent protection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Overcurrent {
    /// Warning threshold in µA.
    pub warn_ua: u32,
    /// Hard limit in µA.
    pub limit_ua: u32,
    /// Three-bit debounce selector.
    pub debounce: u8,
    /// Limit watchdog.
    pub watchdog: bool,
    /// Enable COP.
    pub enable: bool,
}

impl Overcurrent {
    fn codes(self) -> Result<(u16, u16)> {
        let warn = cop(self.warn_ua)?;
        let limit = cop(self.limit_ua)?;
        if warn > limit || self.debounce > 7 {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok((warn, limit))
    }
}
/// Live COP configuration and status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Actual thresholds and switches.
    pub config: Overcurrent,
    /// COP_WARN_STS.
    pub warning: bool,
    /// COP_ALERT_STS.
    pub alert: bool,
}

/// Periodic WCIN soft limit with a negotiated ceiling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WirelessLimit {
    /// Interval between samples.
    pub period: Duration,
    /// Margin over measured current.
    pub headroom_ua: u32,
    /// Increase when this vote limited the path.
    pub step_ua: u32,
    /// Negotiated cap.
    pub ceiling_ua: u32,
}

impl WirelessLimit {
    /// linux: WCIN_INLIM_T, WCIN_INLIM_HEADROOM_MA, WCIN_INLIM_STEP_MV.
    pub const fn linux(ceiling_ua: u32) -> Self {
        Self {
            period: ms(5000),
            headroom_ua: 50_000,
            step_ua: 25_000,
            ceiling_ua,
        }
    }
    /// Next WCIN vote. Pass `limited` only for a new INLIM interrupt
    /// while our previous vote was the active limit. Zero releases.
    pub fn vote(self, previous: u32, measured: u32, limited: bool) -> u32 {
        let target = measured.saturating_add(self.headroom_ua);
        let next = match (previous, limited) {
            (0, _) => target,
            (_, true) => previous.saturating_add(self.step_ua),
            _ => target.min(previous),
        };
        next.min(self.ceiling_ua)
    }
}

impl Charger {
    pub(crate) async fn checked<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        mask: u8,
        v: u8,
    ) -> Result<()> {
        self.c.update_reg8(b, h, r, mask, v).await.map_err(bus)?;
        if self.c.read_reg8(b, h, r).await.map_err(bus)? & mask != v & mask {
            return Err(Error::Device(Fault::Mismatch(r)));
        }
        Ok(())
    }
    pub(crate) async fn protect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        changes: &[(u8, u8, u8)],
    ) -> Result<()> {
        let result = async {
            self.checked(b, h, CNFG_06, CHGPROT, CHGPROT).await?;
            for &(reg, mask, bits) in changes {
                self.checked(b, h, reg, mask, bits).await?;
            }
            Ok(())
        }
        .await;
        if result != Err(Error::Gone) {
            self.secure(b, h).await?;
        }
        result
    }
    /// Re-enable hardware write protection after cancellation or loss of the adapter.
    pub async fn secure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.checked(b, h, CNFG_06, CHGPROT, 0).await
    }
    /// Program the 80-second charger watchdog. Follow with [`Charger::kick`].
    pub async fn watchdog<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: bool,
    ) -> Result<()> {
        self.protect(b, h, &[(CNFG_15, 1, u8::from(enabled))]).await
    }
    /// Program the top-off cutoff and duration. Both are rounded down.
    pub async fn topoff<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ma: u16,
        seconds: u16,
    ) -> Result<()> {
        let v = topoff(ma, seconds).ok_or(Error::Invalid(Invalid::Limits))?;
        self.protect(b, h, &[(CNFG_03, 0x3f, v)]).await
    }
    /// Select 4.7 V instead of 4.6 V input regulation on CHGIN.
    pub async fn high_headroom<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.checked(b, h, SELECT, 0x18, if on { 0x10 } else { 0x08 })
            .await
    }
    /// Read the live comparator values and flags in one burst.
    pub async fn overcurrent<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let mut data = [0; 6];
        self.c
            .write_read(b, h, &[COP_CTRL], &mut data)
            .await
            .map_err(bus)?;
        let [ctrl, db, wl, wh, ll, lh] = data;
        Ok(Status {
            config: Overcurrent {
                warn_ua: u32::from(u16::from_le_bytes([wl, wh])) * 500,
                limit_ua: u32::from(u16::from_le_bytes([ll, lh])) * 500,
                debounce: db & 7,
                watchdog: ctrl & 2 != 0,
                enable: ctrl & 1 != 0,
            },
            warning: ctrl & 0x40 != 0,
            alert: ctrl & 0x80 != 0,
        })
    }
    async fn threshold<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        value: u16,
    ) -> Result<()> {
        self.c.write_reg16_le(b, h, reg, value).await.map_err(bus)?;
        if self.c.read_reg16_le(b, h, reg).await.map_err(bus)? != value {
            return Err(Error::Device(Fault::Mismatch(reg)));
        }
        Ok(())
    }
    /// Change thresholds only while battery charging is disabled.
    /// Program the limit before enabling the comparator.
    pub async fn set_overcurrent<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Overcurrent,
    ) -> Result<()> {
        let (warn, limit) = cfg.codes()?;
        if self.mode(b, h).await? & 15 == CHARGE {
            return Err(Error::Invalid(Invalid::State));
        }
        self.threshold(b, h, COP_LIMIT_L, limit).await?;
        self.threshold(b, h, COP_WARN_L, warn).await?;
        self.checked(b, h, COP_DEBOUNCE, 7, cfg.debounce).await?;
        self.checked(
            b,
            h,
            COP_CTRL,
            3,
            u8::from(cfg.enable) | u8::from(cfg.watchdog) << 1,
        )
        .await
    }
    pub(crate) async fn check_current<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ua: u32,
    ) -> Result<()> {
        let info = self.overcurrent(b, h).await?;
        if info.alert
            || info.config.enable && (info.config.limit_ua < ua || info.config.warn_ua < ua)
        {
            return Err(Error::Device(Fault::Overcurrent));
        }
        Ok(())
    }
    /// Change a confirmed buck current. Raise the COP warning first
    /// when increasing, and lower it last when decreasing. Other path
    /// limits are unchanged. Repeat full configuration after failure.
    pub async fn set_current<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ua: u32,
        t: Timeouts,
    ) -> Result<()> {
        let previous = self.state;
        let expected = match previous {
            ChargeState::Ready => BUCK,
            ChargeState::Charging => CHARGE,
            _ => return Err(Error::Invalid(Invalid::State)),
        };
        let mut limits = self.limits.ok_or(Error::Invalid(Invalid::State))?;
        let target = warning(ua)?;
        let code = current(ua).ok_or(Error::Invalid(Invalid::Limits))?;
        if self.mode(b, h).await? & 15 != expected {
            return Err(Error::Invalid(Invalid::State));
        }
        self.verify(
            b,
            h,
            limits.fields().ok_or(Error::Invalid(Invalid::Limits))?,
        )
        .await?;
        let cop = self.overcurrent(b, h).await?;
        if cop.alert || !cop.config.enable || u32::from(target) * 500 > cop.config.limit_ua {
            return Err(Error::Device(Fault::Overcurrent));
        }
        let raise = cop.config.warn_ua <= u32::from(target) * 500;
        self.limits = None;
        enter(h, &mut self.state, ChargeState::Programming);
        let result = async {
            if raise {
                self.threshold(b, h, COP_WARN_L, target).await?;
                delay(h, t.debounce).await;
            }
            self.checked(b, h, CURRENT, 0x3f, code).await?;
            if !raise {
                delay(h, t.debounce).await;
                self.threshold(b, h, COP_WARN_L, target).await?;
            }
            limits.charge_ua = ua;
            self.limits = Some(limits);
            Ok(())
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                previous
            } else {
                ChargeState::Failed
            },
        );
        result
    }
}
