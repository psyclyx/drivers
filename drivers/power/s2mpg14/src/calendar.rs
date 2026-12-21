//! Binary, 24-hour timekeeping and PMIC reset timers.
//! Linux rtc-s2mpg14.c, RTC_UPDATE requires a low-to-high transition.
use crate::Wait;
use crate::{
    Controller, Error, Fault, Invalid, Result, Unsupported,
    bank::{PM, RTC},
};
use crate::{ctrl::field, error::bus};
use hw::wait::{Paced, delay};
use hw::{Diag, Sleep};
use i2c::I2c;
use rtc::RtcTime;
const CONTROL: u8 = 0;
const UPDATE: u8 = 1;
const SMPL: u8 = 2;
const WTSR: u8 = 3;
const CAPSEL: u8 = 4;
const SECONDS: u8 = 6;
const OSC: u8 = 0x1b;
const NONCE: u8 = 0x1c;
const SCRATCH1: u8 = 0x2d;
hw::flags! {
    /// Retained markers in RTC_SCRATCH1 shared with the battery limiter.
    pub struct Retained(u8) {
        /// USB supply present while discharging.
        USB = 0, "USB_ENABLE_MASK";
        /// Battery overcurrent exceeded the timeout.
        OVERCURRENT = 4, "OCP_TIMEOUT_TRIG_FAULT_OUT_MASK";
    }
}
impl Retained {
    /// Bits owned by the battery limiter.
    pub const MASK: Self = Self::USB.with(Self::OVERCURRENT);

    pub(crate) const fn decode(raw: u8) -> Self {
        Self(raw & Self::MASK.0)
    }
}

const READ: u8 = 1;
const WRITE: u8 = 2;
const ALARM: u8 = 16;
/// RTC alarm slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    /// Alarm zero.
    A0,
    /// Alarm one.
    A1,
}

impl Slot {
    /// Alarm bit in [`crate::Events::bits`] and [`crate::Config::enabled`].
    #[must_use]
    pub const fn source(self) -> u64 {
        match self {
            Self::A0 => crate::irq::main::RTCA0,
            Self::A1 => crate::irq::main::RTCA1,
        }
    }
    /// Select this comparator's interrupt independently of other
    /// sources for use with [`crate::Config::enabled`].
    #[must_use]
    pub const fn with_irq(self, mask: u64, enabled: bool) -> u64 {
        if enabled {
            mask | self.source()
        } else {
            mask & !self.source()
        }
    }
    const fn reg(self) -> u8 {
        match self {
            Self::A0 => 0x0d,
            Self::A1 => 0x14,
        }
    }
    const fn mask(self) -> u8 {
        // The comparator status fields mirror their INT2 bits.
        (self.source() >> 8) as u8
    }
}
/// RTC comparator and status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alarm {
    /// Alarm date.
    pub time: RtcTime,
    /// Enabled fields from seconds to year.
    pub matches: u8,
    /// Corresponding STATUS2 latch.
    pub pending: bool,
}

/// RTC oscillator trim codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Oscillator {
    /// Increase oscillator bias.
    pub bias_up: bool,
    /// Two-bit capacitance.
    pub cap: u8,
    /// Three-bit input trim.
    pub xin: u8,
    /// Three-bit output trim.
    pub xout: u8,
}

/// Main PMIC reset timers, None disables a timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reset {
    /// Sudden momentary power loss, three-bit delay.
    pub smpl: Option<u8>,
    /// Watchdog timer software reset, three-bit delay.
    pub wtsr: Option<u8>,
    /// Cold reset, two-bit delay.
    pub cold: Option<u8>,
    /// Suppress SMPL when JIGONB is low.
    pub check_jig: bool,
}

/// Encode seconds through year, including PM and the one-hot weekday.
pub const fn encode(time: RtcTime) -> Option<[u8; 7]> {
    if time.year < 2000 || time.year > 2127 || !time.is_valid() {
        return None;
    }
    Some([
        time.sec,
        time.min,
        time.hour | (((time.hour >= 12) as u8) << 6),
        1 << time.weekday(),
        time.day,
        time.month,
        (time.year - 2000).cast_unsigned() as u8,
    ])
}
/// Decode a latched date. Alarm enable bits are ignored.
pub const fn decode(data: [u8; 7]) -> Option<RtcTime> {
    let time = RtcTime::new(
        2000 + (data[6] & 127) as i32,
        data[5] & 15,
        data[4] & 31,
        data[2] & 31,
        data[1] & 127,
        data[0] & 127,
    );
    if !time.is_valid() || data[3] & 127 != 1 << time.weekday() {
        return None;
    }
    Some(time)
}
impl Controller {
    /// Read retained battery flags before clearing the previous boot's
    /// record. These bytes do not participate in the RTC shadow latch.
    pub async fn retained<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Retained> {
        self.rtc()?;
        Ok(Retained::decode(
            RTC.read_reg8(b, h, SCRATCH1).await.map_err(bus)?,
        ))
    }

    /// Replace the selected flags, preserving the other firmware fields.
    /// Repeat the same update after cancellation or a bus error. Only
    /// a readback mismatch retries here. The ACPM adapter uses its
    /// atomic masked write, including for a single-bit change.
    /// linux: google_bcl_usb_votable_callback and write_ocp_timeout_flag.
    pub async fn update_retained<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: Retained,
        value: Retained,
    ) -> Result<Retained> {
        self.rtc()?;
        if mask.0 & !Retained::MASK.0 != 0 || value.0 & !mask.0 != 0 {
            return Err(Invalid::Mask.into());
        }
        if mask == Retained::NONE {
            return self.retained(b, h).await;
        }
        let bound = self.timeouts().retained;
        if !bound.is_paced() {
            return Err(Invalid::Setting.into());
        }
        let mut poll = Paced::start(h, Wait::Retained, bound);
        loop {
            b.write_masked8(h, RTC.addr, SCRATCH1, mask.0, value.0)
                .await
                .map_err(bus)?;
            let current = self.retained(b, h).await?;
            if current.0 & mask.0 == value.0 {
                return Ok(poll.ready(current));
            }
            poll.not_yet(current.0).await?;
        }
    }
    async fn rtc_update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        bit: u8,
    ) -> Result<()> {
        let value = RTC.read_reg8(b, h, UPDATE).await.map_err(bus)? & !(READ | WRITE | ALARM | 4);
        RTC.write_reg8(b, h, UPDATE, value).await.map_err(bus)?;
        delay(h, self.timeouts().rtc_clear).await;
        RTC.write_reg8(b, h, UPDATE, value | bit)
            .await
            .map_err(bus)?;
        delay(h, self.timeouts().rtc_latch).await;
        Ok(())
    }
    async fn rtc_write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        data: [u8; 7],
        command: u8,
    ) -> Result<()> {
        let mut buf = [reg; 8];
        buf[1..].copy_from_slice(&data);
        RTC.send(b, h, &buf).await.map_err(bus)?;
        self.rtc_update(b, h, command).await
    }
    async fn rtc_read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
    ) -> Result<[u8; 7]> {
        self.rtc_update(b, h, READ).await?;
        let mut data = [0; 7];
        RTC.write_read(b, h, &[reg], &mut data).await.map_err(bus)?;
        Ok(data)
    }
    fn rtc(&self) -> Result<()> {
        self.running()?;
        if self.chip().main() {
            Ok(())
        } else {
            Err(Error::Unsupported(Unsupported::Bank))
        }
    }
    /// Select binary 24-hour mode on first use. Seed only if the RTC
    /// lost its initialization marker or was in an incompatible mode.
    /// Return true when initialization was required.
    pub async fn init_rtc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        seed: Option<RtcTime>,
    ) -> Result<bool> {
        self.rtc()?;
        if seed.is_some_and(|t| encode(t).is_none()) {
            return Err(Error::Invalid(Invalid::Time));
        }
        self.rtc_update(b, h, READ).await?;
        let mode = RTC.read_reg8(b, h, CONTROL).await.map_err(bus)?;
        let mut nonce = [0; 8];
        RTC.write_read(b, h, &[NONCE], &mut nonce)
            .await
            .map_err(bus)?;
        if mode & 3 == 2 && nonce != [0; 8] {
            return Ok(false);
        }
        b.write_masked8(h, RTC.addr, CONTROL, 3, 2)
            .await
            .map_err(bus)?;
        self.rtc_update(b, h, ALARM).await?;
        if let Some(t) = seed {
            self.set_time(b, h, t).await?;
        }
        if nonce == [0; 8] {
            RTC.write_reg8(b, h, NONCE, 222).await.map_err(bus)?;
        }
        Ok(true)
    }
    /// Coherent read of the running clock.
    pub async fn time<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<RtcTime> {
        self.rtc()?;
        decode(self.rtc_read(b, h, SECONDS).await?).ok_or(Error::Device(Fault::Time))
    }
    /// Set the date and time, including weekday.
    pub async fn set_time<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        time: RtcTime,
    ) -> Result<()> {
        self.rtc()?;
        let data = encode(time).ok_or(Error::Invalid(Invalid::Time))?;
        self.rtc_write(b, h, SECONDS, data, WRITE).await
    }
    /// Disable comparison, transfer the date, then arm the requested
    /// fields. Use 0x7f for a one-time alarm and zero to leave it disabled.
    pub async fn set_alarm<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: Slot,
        time: RtcTime,
        matches: u8,
    ) -> Result<()> {
        self.rtc()?;
        if matches > 0x7f {
            return Err(Error::Invalid(Invalid::Setting));
        }
        let mut data = encode(time).ok_or(Error::Invalid(Invalid::Time))?;
        // Both slots share AUDR. Refresh the shadow first so this write
        // cannot commit another slot's abandoned staging bytes.
        self.rtc_update(b, h, READ).await?;
        self.write_comparator(b, h, slot, data).await?;
        if matches != 0 {
            for (i, v) in data.iter_mut().enumerate() {
                *v |= ((matches >> i) & 1) << 7;
            }
            self.write_comparator(b, h, slot, data).await?;
        }
        Ok(())
    }
    async fn write_comparator<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        slot: Slot,
        data: [u8; 7],
    ) -> Result<()> {
        let reg = slot.reg();
        self.rtc_write(b, h, reg, data, ALARM).await?;
        if self.rtc_read(b, h, reg).await? != data {
            return Err(Fault::Readback(reg).into());
        }
        Ok(())
    }

    /// Set only this alarm's interrupt mask. The comparator continues to
    /// run, so drain any old latched events before arming a new wakeup.
    /// linux: rtc-s2mpg14.c, s2m_rtc_set_alarm_enable.
    pub async fn alarm_irq_enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: Slot,
        enabled: bool,
    ) -> Result<()> {
        self.rtc()?;
        let current = self.enabled();
        let next = slot.with_irq(current, enabled);
        if current != next {
            self.set_interrupts(b, h, next).await?;
        }
        Ok(())
    }

    /// Read programmed alarm and latched status without acknowledging it.
    pub async fn alarm<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: Slot,
    ) -> Result<Alarm> {
        self.rtc()?;
        let data = self.rtc_read(b, h, slot.reg()).await?;
        let time = decode(data).ok_or(Error::Device(Fault::Time))?;
        let matches = data
            .iter()
            .enumerate()
            .fold(0, |mask, (i, x)| mask | ((x >> 7) << i));
        let status = PM.read_reg8(b, h, 0x0b).await.map_err(bus)?;
        Ok(Alarm {
            time,
            matches,
            pending: status & slot.mask() != 0,
        })
    }
    /// Adjust the oscillator without changing reserved fields.
    pub async fn oscillator<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        o: Oscillator,
    ) -> Result<()> {
        self.rtc()?;
        if o.cap > 3 || o.xin > 7 || o.xout > 7 {
            return Err(Error::Invalid(Invalid::Setting));
        }
        field(b, h, RTC, CAPSEL, 7, o.cap | (u8::from(o.bias_up) << 2)).await?;
        field(b, h, RTC, OSC, 0xfc, (o.xin << 5) | (o.xout << 2)).await
    }
    /// Set the main watchdog, cold reset and sudden power loss timers.
    /// Returns whether the SMPL timer was actually enabled.
    pub async fn reset_timers<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        r: Reset,
    ) -> Result<bool> {
        self.rtc()?;
        if r.wtsr > Some(7) || r.smpl > Some(7) || r.cold > Some(3) {
            return Err(Error::Invalid(Invalid::Setting));
        }
        let mut smpl = r.smpl;
        if smpl.is_some() && r.check_jig && PM.read_reg8(b, h, 0x0a).await.map_err(bus)? & 2 == 0 {
            smpl = None;
        }
        let timer = |v: Option<u8>| v.map_or(0, |x| 1 | (x << 1));
        field(b, h, RTC, SMPL, 0x0f, timer(smpl)).await?;
        field(b, h, RTC, WTSR, 0x7f, timer(r.wtsr) | (timer(r.cold) << 4)).await?;
        Ok(smpl.is_some())
    }
    /// Gate the secondary PMIC's hardware reset watchdog.
    pub async fn secondary_watchdog<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: bool,
    ) -> Result<()> {
        self.running()?;
        if self.chip().main() {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        field(b, h, PM, 0x0b, 0x20, u8::from(enabled) << 5).await
    }
}
