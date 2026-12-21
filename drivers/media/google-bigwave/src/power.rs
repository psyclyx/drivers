//! Operating points and bandwidth policy from bigo_pm.c. Tables are
//! supplied by the embedding. Mixed encoder and decoder use takes the
//! componentwise maximum of the relevant rows to avoid order dependence.

use crate::{Fault, Invalid, Result, Revision, Work};
use hw::{Diag, Sleep, error::BusError};
use video::{Direction, Rate, Size};

/// Selection order of the two kernel queues.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Priority {
    /// Priority zero, served first.
    #[default]
    Foreground,
    /// Priority one, served after priority zero.
    Background,
}

/// Workload information supplied by the client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Coded dimensions.
    pub size: Size,
    /// Frames per second.
    pub rate: Rate,
    /// All surfaces use AFBC.
    pub afbc: bool,
    /// Scheduling class.
    pub priority: Priority,
}
impl Stream {
    /// Linear surfaces in priority zero.
    pub const fn new(size: Size, rate: Rate) -> Self {
        Self {
            size,
            rate,
            afbc: false,
            priority: Priority::Foreground,
        }
    }
    /// Complete groups of 1024 pixels per second.
    pub fn load(self) -> Result<u64> {
        if self.size.pixels() == 0 {
            return Err(Invalid::Geometry.into());
        }
        Ok(
            u64::from(self.size.pixels()) * u64::from(self.rate.frames())
                / u64::from(self.rate.seconds())
                / 1024,
        )
    }
}

/// Aggregated demand of the active streams, including the proposed job.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Demand {
    pixels: u64,
    weighted: u64,
    encode: bool,
    decode: bool,
    linear: bool,
}
impl Demand {
    /// Add one stream, counting high-bit-depth samples twice for clock
    /// selection only. Saturation is safe above the largest table entry.
    pub fn add(&mut self, s: Stream, work: Work) -> Result<()> {
        let pixels = s.load()?;
        self.pixels = self.pixels.saturating_add(pixels);
        self.weighted =
            self.weighted
                .saturating_add(if work.high_depth { pixels * 2 } else { pixels });
        self.encode |= work.direction == Direction::Encode;
        self.decode |= work.direction == Direction::Decode;
        self.linear |= !s.afbc;
        Ok(())
    }
    /// True when no session contributes to this requirement.
    pub const fn idle(self) -> bool {
        !self.encode && !self.decode
    }
    /// Unweighted and depth-weighted groups of 1024 pixels per second.
    pub const fn loads(self) -> [u64; 2] {
        [self.pixels, self.weighted]
    }
}

/// Threshold and minimum core frequency.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Opp {
    /// Inclusive load threshold.
    pub units: u32,
    /// Minimum core clock in kHz.
    pub khz: u32,
}

/// Memory bandwidth votes in kilobytes per second.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Bandwidth {
    /// Average reads.
    pub read: u32,
    /// Average writes.
    pub write: u32,
    /// Peak data rate.
    pub peak: u32,
}
impl Bandwidth {
    fn join(self, other: Self) -> Self {
        Self {
            read: self.read.max(other.read),
            write: self.write.max(other.write),
            peak: self.peak.max(other.peak),
        }
    }
}
/// Bandwidth at one unweighted threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Traffic {
    /// Inclusive load threshold.
    pub units: u32,
    /// Decode bandwidth.
    pub decode: Bandwidth,
    /// Encode bandwidth.
    pub encode: Bandwidth,
    /// Bandwidth when every active stream uses compressed surfaces.
    pub afbc: Bandwidth,
}
impl Traffic {
    /// One common entry, as used when optional columns are absent.
    pub const fn common(units: u32, bw: Bandwidth) -> Self {
        Self {
            units,
            decode: bw,
            encode: bw,
            afbc: bw,
        }
    }
}

/// Clock and interconnect requirements for submission or idle.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Vote {
    /// Core clock floor.
    pub khz: u32,
    /// Optional legacy memory clock floor.
    pub memory_khz: u32,
    /// Memory throughput request.
    pub bandwidth: Bandwidth,
}

/// Validated policy for one IP generation.
#[derive(Debug, Clone, Copy)]
pub struct Policy<'a> {
    revision: Revision,
    opp: &'a [Opp],
    traffic: &'a [Traffic],
    maximum: u32,
    memory_khz: u32,
}
impl<'a> Policy<'a> {
    /// Require increasing thresholds covering the largest clock load.
    /// A zero-load entry may request gated clocks. The extra memory floor
    /// is used only on a saturated BigOcean.
    pub fn new(
        revision: Revision,
        opp: &'a [Opp],
        traffic: &'a [Traffic],
        memory_khz: u32,
    ) -> Result<Self> {
        let maximum = opp.last().ok_or(Invalid::Table)?.units;
        if maximum == 0
            || traffic.last().is_none_or(|row| row.units < maximum)
            || opp
                .windows(2)
                .any(|w| w[1].units <= w[0].units || w[1].khz < w[0].khz)
            || opp.iter().any(|v| v.khz == 0 && v.units != 0)
            || traffic.windows(2).any(|w| w[1].units <= w[0].units)
        {
            return Err(Invalid::Table.into());
        }
        Ok(Self {
            revision,
            opp,
            traffic,
            maximum,
            memory_khz,
        })
    }
    /// Configured IP.
    pub const fn revision(self) -> Revision {
        self.revision
    }
    /// Select frequency with depth weighting on Bigwave. Select bandwidth
    /// by unweighted load on both generations.
    pub fn vote(self, d: Demand) -> Vote {
        let threshold = |n: u64| {
            if d.idle() {
                0
            } else {
                n.clamp(1, u64::from(self.maximum)) as u32
            }
        };
        let legacy = self.revision == Revision::Ocean;
        let freq = threshold(if legacy { d.pixels } else { d.weighted });
        let bw = threshold(d.pixels);
        let i = self.opp.partition_point(|r| r.units < freq);
        let khz = self.opp[i].khz.min(self.revision.clock_limit());
        let memory_khz = if legacy && d.weighted > u64::from(self.maximum) {
            self.memory_khz
        } else {
            0
        };
        let row = self.traffic[self.traffic.partition_point(|v| v.units < bw)];
        let bandwidth = if d.idle() {
            Bandwidth::default()
        } else if legacy {
            row.decode
        } else if !d.linear {
            row.afbc
        } else if d.encode && d.decode {
            row.decode.join(row.encode)
        } else if d.encode {
            row.encode
        } else {
            row.decode
        };
        Vote {
            khz,
            memory_khz,
            bandwidth,
        }
    }
}

/// Adapter for external clock, power and bandwidth providers.
/// Applying the same vote repeatedly must be safe.
pub trait Resources {
    /// Provider's error vocabulary.
    type Error: BusError;
    /// Establish all requested levels before returning success.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}

/// Serialized vote state. Failed or abandoned provider calls retain the
/// previous accepted request until [`Self::restore`] succeeds.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Votes {
    active: Vote,
    pending: Option<Vote>,
}
impl Votes {
    /// Last fully acknowledged request.
    pub const fn active(&self) -> Vote {
        self.active
    }
    /// Uncertain transition, if any.
    pub const fn pending(&self) -> Option<Vote> {
        self.pending
    }
    /// Change to an exact vote. Call while the engine is quiescent.
    pub async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        r: &mut impl Resources,
        h: &H,
        vote: Vote,
    ) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Vote.into());
        }
        if self.active == vote {
            return Ok(());
        }
        self.pending = Some(vote);
        r.set(h, vote)
            .await
            .map_err(|e| Fault::Power(e.bus_kind()))?;
        self.active = vote;
        self.pending = None;
        Ok(())
    }
    /// Restore the previous request after a failed or cancelled call.
    pub async fn restore<H: Sleep + Diag + ?Sized>(
        &mut self,
        r: &mut impl Resources,
        h: &H,
    ) -> Result<()> {
        if self.pending.is_some() {
            r.set(h, self.active)
                .await
                .map_err(|e| Fault::Power(e.bus_kind()))?;
            self.pending = None;
        }
        Ok(())
    }
}
