//! Resource calculation following sde_rotator_calc_perf, its aggregate
//! bandwidth vote and sde_mdp_get_ot_limit. Accumulate in wide arithmetic
//! and round constraints up to avoid losing capacity at frame boundaries.
use crate::{Capabilities, Config, Image, Invalid, Job, Limits, Pixel, Result};
use hw::{Diag, Kind, Sleep};

/// Positive rational multiplier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ratio {
    /// Numerator.
    pub numerator: u8,
    /// Denominator.
    pub denominator: u8,
}
impl Ratio {
    /// Unity ratio.
    pub const ONE: Self = Self::new(1, 1);
    /// Construct a ratio, validated on use.
    pub const fn new(numerator: u8, denominator: u8) -> Self {
        Self {
            numerator,
            denominator,
        }
    }
    pub(crate) const fn valid(self) -> bool {
        self.numerator != 0 && self.denominator != 0
    }
}
/// Throughput and integration constraints.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    /// Effective input pixels per cycle.
    pub pixels_per_clock: Ratio,
    /// Clock headroom multiplier.
    pub margin: Ratio,
    /// Fixed processing overhead in microseconds per frame.
    pub overhead_us: u32,
    /// Minimum enabled frequency.
    pub minimum_hz: u64,
    /// Maximum unrounded clock demand. Zero uses the revision limit.
    pub maximum_hz: u64,
    /// Minimum active bus bandwidth in bytes/s.
    pub minimum_bytes: u64,
}
impl Policy {
    /// ROT_PIXEL_PER_CLK, ROT_FUDGE_FACTOR, ROT_OVERHEAD, ROT_MIN_ROT_CLK
    /// and ROT_ENABLE_BW_VOTE from the Linux driver.
    pub const LINUX: Self = Self {
        pixels_per_clock: Ratio::new(36, 10),
        margin: Ratio::new(105, 100),
        overhead_us: 2700,
        minimum_hz: 20_000_000,
        maximum_hz: 0,
        minimum_bytes: 64_000,
    };
    pub(crate) const fn valid(self) -> bool {
        self.pixels_per_clock.valid()
            && self.margin.valid()
            && self.overhead_us < 1_000_000
            && self.minimum_hz != 0
            && (self.maximum_hz == 0 || self.minimum_hz <= self.maximum_hz)
    }
    fn clock(self, pixels: u64, fps: u16) -> Result<u64> {
        let loss = u64::from(fps) * u64::from(self.overhead_us);
        if loss >= 1_000_000 {
            return Err(Invalid::Rate.into());
        }
        let top = u128::from(pixels)
            * u128::from(fps)
            * 1_000_000
            * u128::from(self.pixels_per_clock.denominator)
            * u128::from(self.margin.numerator);
        let bottom = u128::from(1_000_000 - loss)
            * u128::from(self.pixels_per_clock.numerator)
            * u128::from(self.margin.denominator);
        Ok(u64::try_from(top.div_ceil(bottom)).map_err(|_| Invalid::Rate)?)
    }
    fn check_clock(self, caps: Capabilities, hz: u64) -> Result<()> {
        if (self.maximum_hz != 0 && hz > self.maximum_hz)
            || (caps.mdss() >> 28 == 5 && hz > 345_000_000)
        {
            return Err(Invalid::Rate.into());
        }
        Ok(())
    }
}

/// Absolute minimum performance request.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Vote {
    /// Minimum core frequency in Hz.
    pub hz: u64,
    /// Aggregate read and write bytes/s.
    pub bytes: u64,
}
impl Vote {
    /// Release clocks, interconnect and power.
    pub const OFF: Self = Self { hz: 0, bytes: 0 };
    pub(crate) const fn covers(self, other: Self) -> bool {
        self.hz >= other.hz && self.bytes >= other.bytes
    }
}
/// Absolute, idempotent integration grants. Raise interconnect bandwidth,
/// power and clocks before returning success. On a release, keep the bus
/// available until all gates are off. Abandoned operations can be retried
/// or followed by [Vote::OFF].
pub trait Resources {
    /// Apply a complete resource request to one controller.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> impl core::future::Future<Output = core::result::Result<(), Kind>>;
}

/// Workload levels for the controller and VBIF clients.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Reservation {
    /// External resources.
    pub vote: Vote,
    /// Maximum simultaneous requests.
    pub limits: Limits,
}
impl Reservation {
    /// Use one representative job per active stream. The highest frame
    /// rate governs all streams. Empty input selects the idle floor.
    pub fn calculate(caps: Capabilities, cfg: &Config, streams: &[Job]) -> Result<Self> {
        cfg.validate()?;
        let fps = streams.iter().map(|j| j.fps).max().unwrap_or(0);
        let mut demand = Self::default();
        for job in streams {
            job.geometry(caps, cfg)?;
            let one = Self::one(caps, cfg, job, fps)?;
            let add = |x: u64, y| x.checked_add(y).ok_or(Invalid::Rate);
            demand.vote.hz = add(demand.vote.hz, one.vote.hz)?;
            demand.vote.bytes = add(demand.vote.bytes, one.vote.bytes)?;
            demand.limits.read = demand.limits.read.max(one.limits.read);
            demand.limits.write = demand.limits.write.max(one.limits.write);
        }
        let p = cfg.performance;
        demand.vote.hz = demand.vote.hz.max(p.minimum_hz);
        demand.vote.bytes = demand.vote.bytes.max(p.minimum_bytes);
        p.check_clock(caps, demand.vote.hz)?;
        Ok(demand)
    }
    pub(crate) fn one(caps: Capabilities, cfg: &Config, job: &Job, fps: u16) -> Result<Self> {
        let src = &job.source;
        let pixels = u64::from(src.crop.width()) * u64::from(src.crop.height());
        let hz = cfg.performance.clock(pixels, fps)?;
        let read = bandwidth(src, job.compression[0], fps);
        let write = bandwidth(&job.destination, job.compression[1], fps).max(job.prefill);
        let bytes = read.checked_add(write).ok_or(Invalid::Rate)?;
        let limits = if job.inline.is_some() {
            Limits::default()
        } else {
            let pix = if job.shape() {
                Pixel::Abgr8888
            } else {
                job.source.format.pixel
            };
            let max = cfg.interface.limits;
            let rate = pixels * u64::from(job.fps);
            Limits::new(
                limit(caps, pix, rate, max.read),
                limit(caps, pix, rate, max.write),
            )
        };
        Ok(Self {
            vote: Vote { hz, bytes },
            limits,
        })
    }
    pub(crate) const fn covers(self, r: Self) -> bool {
        self.vote.covers(r.vote)
            && self.limits.read >= r.limits.read
            && self.limits.write >= r.limits.write
    }
}
fn bandwidth(s: &Image, ratio: Ratio, fps: u16) -> u64 {
    let p = s.format.pixel;
    let n = u64::from(s.crop.width()) * u64::from(s.crop.height()) * u64::from(fps);
    let bytes = match p {
        Pixel::P010 => n * 3,
        Pixel::Tp10 => n * 2,
        _ if p.subsampling() == (2, 2) => n * 3 / 2,
        _ => n * u64::from(p.bpp()),
    };
    if s.format.compressed() {
        (bytes * u64::from(ratio.denominator)).div_ceil(u64::from(ratio.numerator))
    } else {
        bytes
    }
}
pub(crate) const fn limit(caps: Capabilities, p: Pixel, rate: u64, default: u8) -> u8 {
    if default == 0 {
        return 0;
    }
    if caps.version() == 0x5004 {
        if p.yuv() {
            if rate <= 1088 * 1920 * 30 {
                return 2;
            }
            if rate <= 2560 * 1600 * 60 {
                return 4;
            }
            if rate <= 3840 * 2160 * 30 {
                return 8;
            }
        } else if p.bpp() == 4 && rate <= 2560 * 1600 * 60 {
            return 16;
        }
    } else if caps.mdss() >> 28 == 6 || p.yuv() {
        if rate <= 1088 * 1920 * 30 {
            return 2;
        }
        if rate <= 1088 * 1920 * 60 {
            return 4;
        }
    }
    default
}
