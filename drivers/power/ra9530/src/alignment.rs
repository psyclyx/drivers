//! Load-compensated coil alignment for extended power receivers.
//!
//! See `p9221_align_work` and `p9xxx_align_check` in `p9221_charger.c`.
//! The host selects eligible transmitters and schedules samples. The result
//! is a placement indication. It grants no permission to increase power.

use crate::{
    Controller, Error, Invalid, Mode, Result,
    regs::{EPP_TX_MFG_CODE, IOUT, STATUS, VOUT_ON},
};
use core::time::Duration;
use hw::{Diag, Sleep};
use i2c::I2c;

/// Sampling interval used to tune the filter.
pub const INTERVAL: Duration = Duration::from_millis(100);
const ATTEMPTS: u8 = 30;
const MFG_GOOGLE: u16 = 0x72;
const LENGTH: u16 = 10;

/// One segment of a receiver's measured load curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment {
    /// Frequency at a 100 mA load.
    pub offset_hz: u32,
    /// Magnitude of the frequency change per 10 mA.
    pub hz_per_10ma: u32,
}

/// Calibration supplied by the coil integrator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Curve {
    /// Rising segment at and below the crossover.
    pub low: Segment,
    /// Falling segment above the crossover.
    pub high: Segment,
    /// Select the segment using the filtered load.
    pub crossover_ma: u16,
    /// Signed trim applied after evaluating the chosen segment.
    pub delta_hz: i32,
}

impl Curve {
    fn validate(self) -> Result<()> {
        if self.crossover_ma == 0
            || self.low.offset_hz == 0
            || self.high.offset_hz == 0
            || self.low.hz_per_10ma == 0
            || self.high.hz_per_10ma == 0
        {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok(())
    }

    /// Minimum operating frequency for a centered indication. Clamp load
    /// below 100 mA before scaling. Reject nonpositive or overflowing results.
    pub fn threshold_hz(self, filtered_ma: u16) -> Result<u32> {
        self.validate()?;
        let low = filtered_ma <= self.crossover_ma;
        let segment = if low { self.low } else { self.high };
        let shift =
            i64::from(filtered_ma.saturating_sub(100)) * i64::from(segment.hz_per_10ma) / 10;
        let hz = i64::from(segment.offset_hz)
            + if low { shift } else { -shift }
            + i64::from(self.delta_hz);
        if hz <= 0 {
            return Err(Error::Invalid(Invalid::Limits));
        }
        u32::try_from(hz).map_err(|_| Error::Invalid(Invalid::Limits))
    }
}

/// Placement at one observation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// Current after integer filtering.
    pub filtered_ma: u16,
    /// Threshold at the filtered load.
    pub threshold_hz: u32,
    /// Measured frequency is at or above the threshold.
    pub centered: bool,
    /// First observation or change of placement since the previous observation.
    pub changed: bool,
}

/// Outcome of one scheduled check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Manufacturer discovery is still pending.
    Pending,
    /// Discovery expired, the session ended or the transmitter is ineligible.
    Unavailable,
    /// Current placement on a matching transmitter.
    Sample(Reading),
}

#[derive(Default)]
struct Filter {
    ma: u16,
    count: u16,
    last: Option<bool>,
}

impl Filter {
    fn add(&mut self, ma: u16) {
        // The first ten samples fill a zero-padded window. Thereafter
        // discard one tenth of the sum. Round each division separately.
        if self.count < LENGTH {
            self.count += 1;
        } else {
            self.ma -= self.ma / LENGTH;
        }
        self.ma += ma / LENGTH;
    }

    fn push(&mut self, curve: Curve, ma: u16, khz: u16) -> Result<Reading> {
        self.add(ma);
        let threshold_hz = curve.threshold_hz(self.ma)?;
        let centered = u32::from(khz) * 1000 >= threshold_hz;
        Ok(Reading {
            filtered_ma: self.ma,
            threshold_hz,
            centered,
            changed: self.last.replace(centered) != Some(centered),
        })
    }
}

/// One extended power session with a transmitter approved by the host
/// for the Dream alignment feature. Transmitter IDs are unauthenticated.
pub struct Tracker {
    id: u32,
    curve: Curve,
    remaining: u8,
    filter: Filter,
}

impl Tracker {
    /// Start with an approved, nonzero transmitter ID from
    /// [`Controller::capabilities`]. Discard the tracker at disconnect,
    /// reset, role change or withdrawal of approval.
    pub fn new(id: u32, curve: Curve) -> Result<Self> {
        curve.validate()?;
        if id == 0 {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok(Self {
            id,
            curve,
            remaining: ATTEMPTS,
            filter: Filter::default(),
        })
    }

    fn end(&mut self) -> Status {
        self.remaining = 0;
        Status::Unavailable
    }

    /// Take one sample every [`INTERVAL`]. Zero manufacturer responses
    /// allow up to 30 discovery attempts. Stop on [`Status::Unavailable`].
    /// Failed and cancelled transfers discard the filter history.
    pub async fn poll<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &Controller,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let mut filter = core::mem::take(&mut self.filter);
        c.rx()?;
        if self.remaining == 0 {
            return Ok(Status::Unavailable);
        }
        self.remaining -= 1;
        if !online(c, b, h).await? {
            return Ok(self.end());
        }
        let mfg = c.word(b, h, EPP_TX_MFG_CODE).await?;
        if mfg == 0 && self.remaining != 0 {
            return Ok(Status::Pending);
        }
        if mfg != MFG_GOOGLE || c.tx_id(b, h).await? != self.id {
            return Ok(self.end());
        }

        // Burst from IOUT through OP_FREQ, skipping DIE_TEMP.
        let mut raw = [0; 6];
        c.bytes(b, h, IOUT, &mut raw).await?;
        if c.tx_id(b, h).await? != self.id
            || c.word(b, h, EPP_TX_MFG_CODE).await? != MFG_GOOGLE
            || !online(c, b, h).await?
        {
            return Ok(self.end());
        }
        let reading = filter.push(
            self.curve,
            u16::from_le_bytes([raw[0], raw[1]]),
            u16::from_le_bytes([raw[4], raw[5]]),
        )?;
        self.filter = filter;
        self.remaining = ATTEMPTS;
        Ok(Status::Sample(reading))
    }
}

async fn online<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
    c: &Controller,
    b: &mut B,
    h: &H,
) -> Result<bool> {
    Ok(c.read_mode(b, h).await? == Mode::Extended && c.word(b, h, STATUS).await? & VOUT_ON != 0)
}

#[cfg(kani)]
#[kani::proof]
fn filter_is_bounded() {
    const STEP: u16 = u16::MAX / LENGTH;
    let mut f = Filter {
        ma: kani::any(),
        count: kani::any(),
        last: None,
    };
    kani::assume(f.count <= LENGTH);
    kani::assume(f.ma <= STEP * f.count);
    let sample: u16 = kani::any();
    let previous = f.ma;
    f.add(sample);
    assert!(f.count <= LENGTH);
    assert!(f.ma <= STEP * f.count);
    assert!(f.ma >= previous - previous / LENGTH);
    assert!(f.ma >= sample / LENGTH);
}
