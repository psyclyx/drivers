//! ACPM power statistics from named firmware buffers.
//!
//! See power_stats.c, fw_header/acpm_power_stats.h (Zuma layout)
//! and acpm_flexpmu_dbg.c. Timestamps and accumulated times are in
//! free-running counter ticks. Supply the same counter and frequency
//! when including time in the current state. Counter wrap, all-ones
//! payloads and concurrent firmware writers are handled separately.
use crate::{Controller, Error, Fault, Invalid, Region, Result};
use cpuidle::exynos::{Counters, PowerStats};
use hw::{Barrier, Mmio, time::ticks_to_ns};

/// FLEXPMU_DBG firmware lines hold two reserved words, then 8 bytes.
const fn line(id: u32) -> u32 {
    id * 16 + 8
}
/// Validated region and its exporting firmware.
pub struct FlexPmu<'a, M, S> {
    ctl: &'a Controller<M, S>,
    area: Region,
}
/// Low-power mode counts from adjacent AP and MIF lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sequence {
    /// Early wakeups and completions.
    pub ap: [u32; 2],
    /// Memory interface counters.
    pub mif: [u32; 2],
}

impl<M: Mmio, S: Mmio> FlexPmu<'_, M, S> {
    /// linux: DID_AP_COUNT_SLEEP through DID_MIF_COUNT_SICD.
    pub fn sequence(&self, h: &impl Barrier, sicd: bool) -> Result<Sequence> {
        let mut words = [0; 6];
        self.ctl
            .read(h, self.area, line(if sicd { 24 } else { 22 }), &mut words)?;
        Ok(Sequence {
            ap: [words[0], words[1]],
            mif: [words[4], words[5]],
        })
    }
    /// Firmware data words for one of the 43 exported records.
    pub fn record(&self, h: &impl Barrier, id: u8) -> Result<[u32; 2]> {
        if id >= 43 {
            return Err(Invalid::Size.into());
        }
        let mut out = [0; 2];
        self.ctl.read(h, self.area, line(id.into()), &mut out)?;
        Ok(out)
    }
}
impl<M: Mmio, S: Mmio> PowerStats for FlexPmu<'_, M, S> {
    type Error = Error;
    fn sample(&self, h: &impl Barrier) -> Result<Counters> {
        let seq = self.sequence(h, false)?;
        let flags = self.record(h, 10)?;
        Ok(Counters {
            ap_down: seq.ap[1],
            mif_down: seq.mif[1],
            early: seq.ap[0],
            mif_request: (flags[1] >> 16) as u8,
        })
    }
}

/// Consecutive snapshot comparison limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Maximum reads after the initial sample.
    pub comparisons: u8,
}

impl Retries {
    /// linux: safe_memcpy_fromio.
    pub const LINUX: Self = Self { comparisons: 5 };
}
/// Firmware power statistics blocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Table {
    /// SOC_STATS, low-power states and requests.
    Soc,
    /// CORE_STATS, cluster and individual core power downs.
    Core,
    /// FVP_STATS, DVFS frequency histories.
    Fvp,
    /// PMU_STATS, GSA memory power request.
    Pmu,
    /// LAT_STATS, memory and cache transition timing.
    Latency,
}

impl Table {
    /// Firmware export identifier.
    #[must_use]
    pub const fn name(self) -> &'static [u8] {
        match self {
            Self::Soc => b"SOC_STATS",
            Self::Core => b"CORE_STATS",
            Self::Fvp => b"FVP_STATS",
            Self::Pmu => b"PMU_STATS",
            Self::Latency => b"LAT_STATS",
        }
    }
    /// ABI length in 32-bit words including alignment padding.
    #[must_use]
    pub const fn words(self) -> usize {
        match self {
            Self::Soc => 180,
            Self::Core => 96,
            Self::Fvp => 6 * HISTOGRAM,
            Self::Pmu => 8,
            Self::Latency => 32,
        }
    }
    /// Required scratch space in 32-bit words for [Controller::snapshot].
    #[must_use]
    pub const fn scratch(self) -> usize {
        self.words() * 2
    }
    /// Decode an exact-size export captured by the host.
    pub fn decode(self, words: &[u32]) -> Result<Snapshot<'_>> {
        if words.len() != self.words() {
            return Err(Invalid::Size.into());
        }
        Ok(match self {
            Self::Soc => Snapshot::Soc(Soc(words)),
            Self::Core => Snapshot::Core(Core(words)),
            Self::Fvp => Snapshot::Fvp(Fvp(words)),
            Self::Pmu => Snapshot::Pmu(resource(words, 0)),
            Self::Latency => Snapshot::Latency(Latency(words)),
        })
    }
}
impl<M: Mmio, S: Mmio> Controller<M, S> {
    /// Bind the diagnostic export if this firmware provides it. Check
    /// both sleep records and the MIF request field before handing it out.
    pub fn flexpmu(&self) -> Result<Option<FlexPmu<'_, M, S>>> {
        let Some(area) = self.find(b"FLEXPMU_DBG")? else {
            return Ok(None);
        };
        area.index(line(23), 8)?;
        Ok(Some(FlexPmu { ctl: self, area }))
    }
    /// Require two consecutive identical copies. Each read covers the
    /// entire firmware block. The result only borrows caller scratch.
    /// Absence of one export does not prevent using the others.
    pub fn snapshot<'a>(
        &self,
        h: &impl Barrier,
        table: Table,
        scratch: &'a mut [u32],
        retries: Retries,
    ) -> Result<Option<Snapshot<'a>>> {
        if retries.comparisons == 0 {
            return Err(Invalid::Config.into());
        }
        let Some(r) = self.find(table.name())? else {
            return Ok(None);
        };
        let n = table.words();
        if r.bytes() as usize != n * 4 || scratch.len() < n * 2 {
            return Err(Invalid::Size.into());
        }
        let (first, second) = scratch[..n * 2].split_at_mut(n);
        self.read(h, r, 0, first)?;
        for i in 0..retries.comparisons {
            self.read(h, r, 0, if i & 1 == 0 { second } else { first })?;
            if first == second {
                return table.decode(first).map(Some);
            }
        }
        Err(Fault::Unstable.into())
    }
}
/// One immutable, size-checked block. Select an individual record
/// without copying the rest of the image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Snapshot<'a> {
    /// System and per-user accounting.
    Soc(Soc<'a>),
    /// Cluster and CPU accounting.
    Core(Core<'a>),
    /// Voltage and frequency histories.
    Fvp(Fvp<'a>),
    /// GSA MIF power requests.
    Pmu(Resource),
    /// MIF and SLC latencies.
    Latency(Latency<'a>),
}
#[inline]
fn wide(words: &[u32], i: usize) -> u64 {
    u64::from(words[i]) | u64::from(words[i + 1]) << 32
}
fn resource(words: &[u32], i: usize) -> Resource {
    Resource {
        count: wide(words, i),
        total: wide(words, i + 2),
        begin: wide(words, i + 4),
        end: wide(words, i + 6),
    }
}
/// Resource down time or request up time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resource {
    /// Number of entries or requests.
    pub count: u64,
    /// Accumulated ticks in completed intervals.
    pub total: u64,
    /// Last entry or assertion.
    pub begin: u64,
    /// Last exit or release.
    pub end: u64,
}

impl Resource {
    /// Include the open interval, if any. An earlier observation time
    /// cannot contribute negative ticks.
    #[inline]
    #[must_use]
    pub const fn ticks(self, now: u64) -> u64 {
        if self.begin > self.end {
            self.total.saturating_add(now.saturating_sub(self.begin))
        } else {
            self.total
        }
    }
    /// Convert residency to nanoseconds at the free-running counter rate.
    #[must_use]
    pub const fn nanos(self, now: u64, hz: u32) -> u64 {
        ticks_to_ns(self.ticks(now), hz)
    }
}
/// Application processor transition accounting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LowPower {
    /// Success count and low-power intervals.
    pub residency: Resource,
    /// Cancelled entries.
    pub early: u64,
    /// Failed sequences.
    pub errors: u64,
}

/// Firmware statistics index, independent of CPU hint IDs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// System idle.
    Sicd,
    /// Suspend.
    Sleep,
    /// Suspend with cache monitoring.
    SlcMonitor,
    /// Suspend with HSI1 retained.
    Hsi1On,
    /// Stop.
    Stop,
}

/// Non-AP MIF requesters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Client {
    /// Always-on processor.
    Aoc,
    /// Security processor.
    Gsa,
    /// Tensor processor.
    Tpu,
    /// Aurora.
    Aur,
}

/// System power mode counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Soc<'a>(&'a [u32]);
impl Soc<'_> {
    /// Application processor counters for a power mode.
    #[must_use]
    pub fn low_power(self, mode: Mode) -> LowPower {
        let i = mode as usize * 12;
        LowPower {
            residency: Resource {
                count: wide(self.0, i),
                total: wide(self.0, i + 6),
                begin: wide(self.0, i + 8),
                end: wide(self.0, i + 10),
            },
            early: wide(self.0, i + 2),
            errors: wide(self.0, i + 4),
        }
    }
    /// Memory interface shutdowns.
    #[must_use]
    pub fn mif(self, mode: Mode) -> Resource {
        resource(self.0, 60 + mode as usize * 8)
    }
    /// Outstanding time by memory client.
    #[must_use]
    pub fn mif_request(self, client: Client) -> Resource {
        resource(self.0, 100 + client as usize * 8)
    }
    /// System level cache shutdowns.
    #[must_use]
    pub fn slc(self, mode: Mode) -> Resource {
        resource(self.0, 132 + mode as usize * 8)
    }
    /// AoC cache requests.
    #[must_use]
    pub fn slc_request(self) -> Resource {
        resource(self.0, 172)
    }
}
/// Cluster and CPU power-down intervals. CPU numbers use physical
/// firmware slots, including unpopulated positions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Core<'a>(&'a [u32]);
impl Core<'_> {
    /// One of three clusters.
    #[must_use]
    pub fn cluster(self, id: usize) -> Option<Resource> {
        (id < 3).then(|| resource(self.0, id * 8))
    }
    /// One of nine core slots, counting C2 residency.
    #[must_use]
    pub fn cpu(self, id: usize) -> Option<Resource> {
        (id < 9).then(|| resource(self.0, 24 + id * 8))
    }
}

/// FVP histogram domains.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Domain {
    /// Memory interface.
    Mif,
    /// Tensor processor.
    Tpu,
    /// CPU cluster zero.
    Cluster0,
    /// CPU cluster one.
    Cluster1,
    /// CPU cluster two.
    Cluster2,
    /// Aurora.
    Aur,
}

/// Six frequency histograms.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fvp<'a>(&'a [u32]);
/// Maximum frequency bins in a single domain.
pub const BINS: usize = 20;
// Two arrays of u64, a u64 timestamp, a u32 frequency table,
// the current frequency and one word of tail padding.
const HISTOGRAM: usize = BINS * 5 + 4;
/// A single domain's frequency distribution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Histogram<'a>(&'a [u32]);
impl<'a> Fvp<'a> {
    /// Select a domain without reading beyond its export.
    #[must_use]
    pub fn domain(self, id: Domain) -> Histogram<'a> {
        let base = id as usize * HISTOGRAM;
        Histogram(&self.0[base..base + HISTOGRAM])
    }
}
/// One valid histogram entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bin {
    /// Firmware frequency.
    pub frequency: u32,
    /// Times selected.
    pub count: u64,
    /// Total ticks at this frequency including current interval.
    pub ticks: u64,
}

impl Histogram<'_> {
    /// Most recently selected frequency.
    #[must_use]
    pub fn current(self) -> u32 {
        self.0[BINS * 5 + 2]
    }
    /// Time of the most recent change.
    #[must_use]
    pub fn changed(self) -> u64 {
        wide(self.0, BINS * 4)
    }
    /// Stop at the first zero entry or the end of a full histogram.
    pub fn bins(self, now: u64) -> impl Iterator<Item = Bin> {
        let current = self.current();
        let elapsed = now.saturating_sub(self.changed());
        self.0[BINS * 4 + 2..][..BINS]
            .iter()
            .copied()
            .take_while(|&f| f != 0)
            .enumerate()
            .map(move |(i, frequency)| Bin {
                frequency,
                count: wide(self.0, 2 * (BINS + i)),
                ticks: wide(self.0, 2 * i).saturating_add(if current == frequency {
                    elapsed
                } else {
                    0
                }),
            })
    }
}
/// Memory and cache latency slots.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Transition {
    /// Memory interface down.
    MifDown,
    /// Memory interface up.
    MifUp,
    /// Cache down.
    SlcDown,
    /// Cache up.
    SlcUp,
}

/// Transition latency in ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// Cumulative ticks.
    pub total: u64,
    /// Measurements.
    pub count: u64,
    /// Smallest observed latency, valid for nonempty records.
    pub minimum: u64,
    /// Largest observed latency.
    pub maximum: u64,
}

impl Range {
    /// Average in nanoseconds, absent if no completed transition or no clock.
    #[must_use]
    pub fn average_ns(self, hz: u32) -> Option<u64> {
        if hz == 0 {
            return None;
        }
        ticks_to_ns(self.total, hz).checked_div(self.count)
    }
}
/// Memory interface and cache transition timings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Latency<'a>(&'a [u32]);
impl Latency<'_> {
    /// Read one latency summary.
    #[must_use]
    pub fn get(self, transition: Transition) -> Range {
        let i = transition as usize * 8;
        Range {
            total: wide(self.0, i),
            count: wide(self.0, i + 2),
            minimum: wide(self.0, i + 4),
            maximum: wide(self.0, i + 6),
        }
    }
}
