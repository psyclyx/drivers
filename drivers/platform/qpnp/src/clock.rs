//! PMK8350 clock. linux: drivers/rtc/rtc-pm8xxx.c pmk8350_regs.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus};
use hw::{Diag, Sleep};
use rtc::RtcTime;
use spmi::{Peripheral, Spmi};

const ENABLE: u8 = 0x80;
const CTRL: u8 = 0x46;
const WRITE: u8 = 0x40;
const READ: u8 = 0x48;

/// Hardware alarm, in whole seconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Alarm {
    /// UTC expiration.
    pub time: RtcTime,
    /// Comparator enabled.
    pub enabled: bool,
}
#[derive(Clone, Copy)]
struct Enables {
    rtc: bool,
    alarm: bool,
}

async fn gate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    enabled: bool,
) -> Result<()> {
    let next = if enabled { ENABLE } else { 0 };
    if !page
        .update_checked(b, h, CTRL, ENABLE, next)
        .await
        .map_err(bus)?
    {
        return Err(Fault::Clock(page.id()).into());
    }
    Ok(())
}
/// The PMK8350's separate RTC and alarm peripheral pages.
pub struct Clock {
    rtc: Peripheral,
    alarm: Peripheral,
    allow_set: bool,
    restore: Option<Enables>,
}
fn seconds(time: RtcTime) -> Result<[u8; 4]> {
    if !(1970..=2106).contains(&time.year) || !time.is_valid() {
        return Err(Error::Invalid(Invalid::Time));
    }
    u32::try_from(time.to_secs())
        .map(u32::to_le_bytes)
        .map_err(|_| Error::Invalid(Invalid::Time))
}
fn date(raw: [u8; 4]) -> RtcTime {
    RtcTime::from_secs(u32::from_le_bytes(raw).into())
}
impl Clock {
    /// Supply the RTC and alarm pages from the PMIC resources. Pass
    /// true for `allow_set` only where firmware permits setting time.
    pub const fn new(rtc: Peripheral, alarm: Peripheral, allow_set: bool) -> Self {
        Self {
            rtc,
            alarm,
            allow_set,
            restore: None,
        }
    }
    /// A cancelled or failed time update requires [`Self::set_time`]
    /// with a fresh timestamp before other clock operations can resume.
    #[must_use]
    pub const fn needs_time(&self) -> bool {
        self.restore.is_some()
    }
    fn ready(&self) -> Result<()> {
        if self.needs_time() {
            return Err(Invalid::TimeUpdate.into());
        }
        Ok(())
    }
    /// Enable the clock, preserving any boot alarm.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.ready()?;
        gate(b, h, self.rtc, true).await
    }
    /// Repeat the multi-byte read on low byte rollover.
    /// linux: pm8xxx_rtc_read_time.
    pub async fn time<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<RtcTime> {
        self.ready()?;
        let mut value = [0; 4];
        self.rtc.read(b, h, READ, &mut value).await.map_err(bus)?;
        if self.rtc.byte(b, h, READ).await.map_err(bus)? < value[0] {
            self.rtc.read(b, h, READ, &mut value).await.map_err(bus)?;
        }
        Ok(date(value))
    }
    /// Commit the low byte last. If the operation is interrupted,
    /// retry with a fresh time. The original enables survive retries.
    /// linux: pm8xxx_rtc_set_time.
    pub async fn set_time<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        time: RtcTime,
    ) -> Result<()> {
        if !self.allow_set {
            return Err(Error::Unsupported(Unsupported::ReadOnly));
        }
        let value = seconds(time)?;
        let saved = if let Some(saved) = self.restore {
            saved
        } else {
            let alarm = self.alarm.byte(b, h, CTRL).await.map_err(bus)? & ENABLE != 0;
            let rtc = self.rtc.byte(b, h, CTRL).await.map_err(bus)? & ENABLE != 0;
            let saved = Enables { rtc, alarm };
            // Record both gates before the first transfer which can change
            // either. A completion can be lost after the device acted.
            self.restore = Some(saved);
            saved
        };
        gate(b, h, self.alarm, false).await?;
        gate(b, h, self.rtc, false).await?;
        self.rtc.write(b, h, WRITE, &[0]).await.map_err(bus)?;
        self.rtc
            .write(b, h, WRITE + 1, &value[1..])
            .await
            .map_err(bus)?;
        self.rtc
            .write(b, h, WRITE, &value[..1])
            .await
            .map_err(bus)?;
        if saved.rtc {
            gate(b, h, self.rtc, true).await?;
        }
        if saved.alarm {
            gate(b, h, self.alarm, true).await?;
        }
        self.restore = None;
        Ok(())
    }
    /// Read the comparator and its enable flag.
    pub async fn alarm<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Alarm> {
        self.ready()?;
        let mut value = [0; 4];
        self.alarm
            .read(b, h, WRITE, &mut value)
            .await
            .map_err(bus)?;
        Ok(Alarm {
            time: date(value),
            enabled: self.alarm.byte(b, h, CTRL).await.map_err(bus)? & ENABLE != 0,
        })
    }
    /// Program the alarm with the comparator masked.
    pub async fn set_alarm<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        a: Alarm,
    ) -> Result<()> {
        self.ready()?;
        let value = seconds(a.time)?;
        gate(b, h, self.alarm, false).await?;
        self.compare(b, h, value).await?;
        if a.enabled {
            gate(b, h, self.alarm, true).await?;
        }
        Ok(())
    }
    async fn compare<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        value: [u8; 4],
    ) -> Result<()> {
        self.alarm.write(b, h, WRITE, &value).await.map_err(bus)?;
        let mut readback = [0; 4];
        self.alarm
            .read(b, h, WRITE, &mut readback)
            .await
            .map_err(bus)?;
        if readback != value {
            return Err(Fault::Clock(self.alarm.id()).into());
        }
        Ok(())
    }
    /// Enable a previously programmed alarm. Disabling through this
    /// operation clears its deadline. Use [`Self::ack`] instead for
    /// a fired alarm, which keeps the comparator value.
    /// linux: pm8xxx_rtc_alarm_irq_enable.
    pub async fn alarm_irq_enable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: bool,
    ) -> Result<()> {
        self.ready()?;
        gate(b, h, self.alarm, enabled).await?;
        if !enabled {
            self.compare(b, h, [0; 4]).await?;
        }
        Ok(())
    }
    /// Disable and clear a one-shot alarm before clearing the QPNP latch.
    pub async fn ack<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.ready()?;
        gate(b, h, self.alarm, false).await?;
        let ctrl2 = self.alarm.byte(b, h, 0x48).await.map_err(bus)?;
        self.alarm
            .write(b, h, 0x48, &[ctrl2 | 1])
            .await
            .map_err(bus)
    }
}
