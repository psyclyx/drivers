//! Twelve-channel ODPM, filtered samples and accumulator snapshots.
//! Linux s2mpg1415-meter.h, s2mpg14-powermeter.c and s2mpg15-powermeter.c.
use crate::{Chip, Controller, Error, Invalid, Rail, Result, Wait, bank::METER};
use crate::{Fault, ctrl::field, error::bus};
use core::time::Duration;
use hw::{
    Bound,
    wait::{Paced, delay},
};
use hw::{Diag, Instant, Sleep};
use i2c::I2c;

const CTRL1: u8 = 8;
const CTRL2: u8 = 9;
const ACC_MODE: u8 = 11;
const LPF_MODE: u8 = 13;
const BUCKEN: u8 = 15;
const MUX: u8 = 0x11;
const COEFF: u8 = 0x1d;
const WARN: u8 = 0x31;
const ACC: u8 = 0x63;
const COUNT: u8 = 0xab;
const LPF: u8 = 0xae;
const ASYNC: u8 = 128;
/// Number of simultaneous measurements.
pub const CHANNELS: usize = 12;
/// Meter mux input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// Disconnect.
    Off,
    /// On-die regulator.
    Supply(Rail),
    /// External voltage or power input, zero to two.
    Sense(u8),
    /// Battery voltage.
    Battery,
    /// External current input, zero to two.
    Shunt(u8),
}

impl Input {
    /// MUXSEL value for a supported input.
    pub fn select(self, chip: Chip) -> Result<u8> {
        match self {
            Self::Off => Ok(0),
            Self::Supply(r) => {
                chip.descriptor(r)?;
                Ok(match r {
                    Rail::Ldo(i) => 0x20 + i,
                    Rail::Buck(i) => i,
                    Rail::BuckD => 13,
                    Rail::BuckA => 14,
                    Rail::BuckC => 15,
                    Rail::Boost => 16,
                })
            }
            Self::Sense(i) if i < 3 => Ok(0x1c + i),
            Self::Shunt(i) if i < 3 => Ok(0x5c + i),
            Self::Battery => Ok(0x1f),
            _ => Err(Error::Invalid(Invalid::Channel)),
        }
    }
}
/// Sampling frequency in hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Rate {
    /// 7.8125 Hz.
    Hz7_8125,
    /// 15.625 Hz.
    Hz15_625,
    /// 31.25 Hz.
    Hz31_25,
    /// 62.5 Hz.
    Hz62_5,
    /// 125 Hz.
    Hz125,
    /// 250 Hz, internal only.
    Hz250,
    /// 1 kHz, internal only.
    Hz1000,
}

impl Rate {
    /// Nominal samples per second scaled by one million.
    pub const fn microhertz(self) -> u32 {
        match self {
            Self::Hz1000 => 1_000_000_000,
            _ => 7_812_500 << (self as u8),
        }
    }
    /// Worst-case internal sample period, polled in sixteen steps.
    pub const fn acquisition(self) -> Bound {
        let period = if matches!(self, Self::Hz1000) {
            1000
        } else {
            128_000 >> (self as u8)
        };
        Bound::new(
            Duration::from_micros(period),
            Duration::from_micros(period / 16),
        )
    }
}
/// ODPM channel enables and selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Meter {
    /// Internal sample rate.
    pub internal: Rate,
    /// External sample rate.
    pub external: Rate,
    /// Enabled buck current monitors, B1 at bit zero.
    pub bucks: u16,
    /// Three-bit external input enable mask.
    pub external_mask: u8,
    /// Mux input per channel.
    pub inputs: [Input; CHANNELS],
    /// One bit per accumulator channel, clear for power.
    pub current_acc: u16,
    /// One bit per filtered channel, clear for power.
    pub current_lpf: u16,
}

/// Low-pass filter and warning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// LPF coefficient.
    pub coefficient: u8,
    /// Hardware power warning code.
    pub warning: u8,
}

/// One latched set of twelve 41-bit accumulators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Accumulated {
    /// Channel sums.
    pub sum: [u64; CHANNELS],
    /// Shared 20-bit sample count.
    pub count: u32,
}

/// Meter scale to apply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// Microamps.
    Current,
    /// Microwatts.
    Power,
}

/// Scale of a regulator monitor. The current LSB is the full-scale
/// current divided by 4095. Power has an additional voltage factor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scale {
    ma: u16,
    divisor: u8,
}
impl Chip {
    /// Internal rail current and power resolution. External sensors
    /// depend on the caller's shunt resistance and voltage routing.
    pub fn scale(self, rail: Rail) -> Result<Scale> {
        self.descriptor(rail)?;
        let (ma, divisor) = match (self, rail) {
            (Self::S2mpg14, Rail::Buck(2 | 4)) | (Self::S2mpg15, Rail::Buck(1 | 2 | 12)) => {
                (9000, 160)
            }
            (Self::S2mpg14, Rail::Buck(3 | 5 | 7)) => (13500, 160),
            (Self::S2mpg15, Rail::Buck(7) | Rail::BuckD | Rail::BuckA) => (4500, 80),
            (_, Rail::Buck(_) | Rail::BuckC) => (4500, 160),
            (_, Rail::Boost) => (3600, 80),
            (Self::S2mpg14, Rail::Ldo(n)) => match n {
                18 => (150, 80),
                5 | 7 | 14 | 19 | 20 | 23 => (150, 40),
                9 | 10 => (300, 80),
                4 | 21 | 25 => (300, 40),
                3 | 8 => (450, 160),
                16 | 22 => (450, 80),
                24 => (600, 40),
                1 | 6 => (800, 80),
                13 | 17 => (800, 160),
                2 => (800, 40),
                _ => (1200, 160),
            },
            (Self::S2mpg15, Rail::Ldo(n)) => match n {
                1 | 2 => (1200, 160),
                3 => (450, 80),
                9 => (150, 80),
                12..=14 => (300, 40),
                21 | 23 | 24 => (800, 80),
                _ => (150, 40),
            },
            _ => return Err(Error::Invalid(Invalid::Rail)),
        };
        Ok(Scale { ma, divisor })
    }
}
impl Scale {
    /// Milliamps or milliwatts per code with 30 fractional bits.
    /// linux: s2mpg1415-register.h. The DVS NLDO 450 mA coefficient
    /// is published to six significant digits (0.000686813).
    pub(crate) fn milli_q30(self, quantity: Quantity) -> u32 {
        let divisor = match quantity {
            Quantity::Power if self.ma == 450 && self.divisor == 160 => return 737_459,
            Quantity::Power => u64::from(self.divisor),
            Quantity::Current => 1,
        };
        ((u64::from(self.ma) << 30) / (4095 * divisor)) as u32
    }
    /// Convert a filtered code or mean accumulator in one division.
    /// Use a count of one for a filtered code.
    pub fn mean(self, quantity: Quantity, sum: u64, count: u32) -> Option<u64> {
        if count == 0 || count > 0x000f_ffff || sum >= 1 << 41 {
            return None;
        }
        let unit = match quantity {
            Quantity::Current => 1,
            Quantity::Power => u64::from(self.divisor),
        };
        let numerator = u128::from(sum) * u128::from(self.ma) * 1000;
        let denominator = u128::from(u64::from(count) * 4095 * unit);
        Some((numerator / denominator) as u64)
    }
}
impl Meter {
    fn muxes(&self, chip: Chip) -> Result<[u8; CHANNELS]> {
        if self.external as u8 > Rate::Hz125 as u8
            || self.external_mask > 7
            || self.current_acc > 0xfff
            || self.current_lpf > 0xfff
            || chip.main() && self.bucks > 0x1ff
        {
            return Err(Error::Invalid(Invalid::Sample));
        }
        let mut mux = [0; CHANNELS];
        for (dst, input) in mux.iter_mut().zip(self.inputs) {
            *dst = input.select(chip)?;
        }
        Ok(mux)
    }
}
impl Controller {
    /// Validate the whole plan first. Stop acquisitions while routing
    /// the channels and preserve the NTC sampling field. Reapply the full
    /// plan after any failure. Start a new accounting interval afterwards.
    pub async fn configure_meter<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: &Meter,
    ) -> Result<()> {
        self.running()?;
        let mux = cfg.muxes(self.chip())?;
        self.snapshot_ready(b, h, cfg.internal.acquisition())
            .await?;
        field(b, h, METER, CTRL1, 0x1f, (cfg.internal as u8) << 2).await?;
        let ext = cfg.external as u8 | (cfg.external_mask << 3);
        field(b, h, METER, CTRL2, 0x3f, ext).await?;
        self.buck_channels(b, h, cfg.bucks).await?;
        for (i, code) in mux.into_iter().enumerate() {
            self.meter_mux(b, h, i, code).await?;
        }
        for (reg, value) in [(ACC_MODE, cfg.current_acc), (LPF_MODE, cfg.current_lpf)] {
            let [lo, hi] = value.to_le_bytes();
            field(b, h, METER, reg, u8::MAX, lo).await?;
            field(b, h, METER, reg + 1, 0x0f, hi).await?;
        }
        self.meter_enable(b, h, true, cfg.external_mask != 0).await
    }
    pub(crate) async fn buck_channels<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        active: u16,
    ) -> Result<()> {
        let [lo, hi] = active.to_le_bytes();
        METER.send(b, h, &[BUCKEN, lo, hi]).await.map_err(bus)?;
        let mask = if self.chip().main() { 0x1ff } else { u16::MAX };
        if METER.read_reg16_le(b, h, BUCKEN).await.map_err(bus)? & mask != active {
            return Err(Fault::Readback(BUCKEN).into());
        }
        Ok(())
    }
    pub(crate) async fn meter_mux<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        index: usize,
        code: u8,
    ) -> Result<()> {
        field(b, h, METER, MUX + index as u8, 0x7f, code).await
    }
    /// Gate the internal and external meters.
    pub async fn meter_enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        internal: bool,
        external: bool,
    ) -> Result<()> {
        self.running()?;
        field(
            b,
            h,
            METER,
            CTRL1,
            3,
            u8::from(internal) | (u8::from(external) << 1),
        )
        .await
    }
    pub(crate) async fn pulse_meter<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.settle.arm(self.timeouts().meter_reset);
        b.write_masked8(h, METER.addr, ACC_MODE + 1, 0x40, 0x40)
            .await
            .map_err(bus)?;
        self.settle(h).await;
        field(b, h, METER, CTRL1, 1, 1).await
    }
    /// Set one meter channel's filter coefficient and warning threshold.
    pub async fn filter<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: u8,
        settings: Filter,
    ) -> Result<()> {
        self.running()?;
        if channel >= CHANNELS as u8 {
            return Err(Error::Invalid(Invalid::Channel));
        }
        field(b, h, METER, COEFF + channel, u8::MAX, settings.coefficient).await?;
        field(b, h, METER, WARN + channel, u8::MAX, settings.warning).await
    }
    /// Select one quantity on all low-pass outputs and wait through
    /// the acquisition window. Accumulator modes stay untouched.
    pub async fn filter_mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        quantity: Quantity,
        rate: Rate,
    ) -> Result<()> {
        self.running()?;
        let bits = match quantity {
            Quantity::Power => 0,
            Quantity::Current => u8::MAX,
        };
        field(b, h, METER, LPF_MODE, u8::MAX, bits).await?;
        field(b, h, METER, LPF_MODE + 1, 15, bits).await?;
        delay(h, rate.acquisition().limit).await;
        Ok(())
    }
    /// Latest 21-bit low-pass filtered sample.
    pub async fn filtered<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        channel: u8,
    ) -> Result<u32> {
        self.running()?;
        if channel >= CHANNELS as u8 {
            return Err(Error::Invalid(Invalid::Channel));
        }
        let mut bytes = [0; 4];
        METER
            .write_read(b, h, &[LPF + 3 * channel], &mut bytes[..3])
            .await
            .map_err(bus)?;
        Ok(u32::from_le_bytes(bytes) & 0x1f_ffff)
    }
    /// Trigger and await an asynchronous snapshot. A zero count denotes
    /// an empty interval. Never combine partial sums from different latches.
    pub async fn accumulate<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bound: Bound,
    ) -> Result<Accumulated> {
        self.trigger_snapshot(b, h, bound).await?;
        self.read_snapshot(b, h).await
    }
    pub(crate) async fn trigger_snapshot<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bound: Bound,
    ) -> Result<Instant> {
        self.running()?;
        if !bound.is_paced() {
            return Err(Invalid::Sample.into());
        }
        // Drain a previous request on recovery. Rewriting the same high
        // bit cannot start another conversion.
        self.snapshot_ready(b, h, bound).await?;
        b.write_masked8(h, METER.addr, CTRL2, ASYNC, ASYNC)
            .await
            .map_err(bus)?;
        // linux: s2mpg1415_meter_set_async_blocking timestamps the write.
        let latch = h.now();
        self.snapshot_ready(b, h, bound).await?;
        Ok(latch)
    }
    async fn snapshot_ready<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        bound: Bound,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Snapshot, bound);
        loop {
            let status = METER.read_reg8(b, h, CTRL2).await.map_err(bus)?;
            if status & ASYNC == 0 {
                poll.ready(());
                break;
            }
            poll.not_yet(status).await?;
        }
        Ok(())
    }
    pub(crate) async fn read_snapshot<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Accumulated> {
        let mut sum = [0; CHANNELS];
        for (i, code) in sum.iter_mut().enumerate() {
            let mut bytes = [0; 8];
            METER
                .write_read(b, h, &[ACC + 6 * i as u8], &mut bytes[..6])
                .await
                .map_err(bus)?;
            *code = u64::from_le_bytes(bytes) & 0x01ff_ffff_ffff;
        }
        let mut bytes = [0; 4];
        METER
            .write_read(b, h, &[COUNT], &mut bytes[..3])
            .await
            .map_err(bus)?;
        let count = u32::from_le_bytes(bytes) & 0x000f_ffff;
        Ok(Accumulated { sum, count })
    }
}
