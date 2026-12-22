//! Frequency selection. Linux governor_memlat.c, governor_dsulat.c,
//! gs_governor_{memlat,dsulat,utils}.c.
use crate::{Invalid, Result, Sample};
/// Lookup semantics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rule {
    /// Qualcomm devfreq, upper row with keys in whole MHz.
    CeilingMhz,
    /// Exynos devfreq, lower row with keys in whole MHz.
    FloorMhz,
    /// GS latency governor, lower row with keys in kHz.
    FloorKhz,
}

impl Rule {
    fn key(self, khz: u32) -> u32 {
        match self {
            Self::FloorKhz => khz,
            _ => khz / 1000,
        }
    }
}
/// CPU frequency or primary clock threshold and corresponding output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Input in kHz.
    pub khz: u32,
    /// Requested output in the target domain's units.
    pub target: u32,
}

/// Validated frequency curve. Zero below the first row for floor lookups.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Table<'a> {
    rule: Rule,
    points: &'a [Point],
}
impl<'a> Table<'a> {
    /// Construct a monotone mapping. Keys must remain distinct after
    /// conversion to the resolution used by the chosen governor.
    pub fn new(rule: Rule, points: &'a [Point]) -> Result<Self> {
        if points.first().is_none_or(|p| rule.key(p.khz) == 0)
            || points
                .windows(2)
                .any(|w| rule.key(w[0].khz) >= rule.key(w[1].khz) || w[0].target > w[1].target)
        {
            return Err(Invalid::Table.into());
        }
        Ok(Self { rule, points })
    }
    /// Lookup rule.
    #[must_use]
    pub const fn rule(self) -> Rule {
        self.rule
    }
    /// Translate a measured clock into an output request.
    /// linux: core_to_dev_freq, gs_governor_core_to_dev_freq.
    #[must_use]
    #[inline]
    pub fn lookup(self, khz: u32) -> u32 {
        let key = self.rule.key(khz);
        if key == 0 {
            return 0;
        }
        let index = match self.rule {
            Rule::CeilingMhz => self
                .points
                .partition_point(|p| self.rule.key(p.khz) < key)
                .min(self.points.len() - 1),
            _ => match self
                .points
                .partition_point(|p| self.rule.key(p.khz) <= key)
                .checked_sub(1)
            {
                Some(i) => i,
                None => return 0,
            },
        };
        self.points[index].target
    }
}
/// Miss source for an instruction-to-miss ratio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cache {
    /// L2 refill events.
    L2,
    /// Last-level misses.
    L3,
}

/// Cycle source for the stall test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// Backend stalls, or all cycles when the event is absent.
    Backend,
    /// Memory backend stalls.
    Memory,
}

/// Alternative latency test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Writeback {
    /// Minimum writebacks per 10,000 last-level accesses.
    pub floor: u16,
    /// Maximum instructions per cache miss.
    pub ratio: u32,
}

/// Latency thresholds, in instructions and basis points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// Which cache supplies misses.
    pub cache: Cache,
    /// Which counter supplies stalls.
    pub stall: Stall,
    /// Maximum instructions per cache miss.
    pub ratio: u32,
    /// Minimum stalled cycles per 10,000 CPU cycles.
    pub floor: u16,
    /// Optional alternative writeback condition.
    pub writeback: Option<Writeback>,
}

impl Filter {
    /// Qualcomm register_common defaults. Enable the writeback filter
    /// only on CPUs exposing the optional pair of events.
    #[must_use]
    pub const fn qcom(cache: Cache, writeback: bool) -> Self {
        Self {
            cache,
            stall: Stall::Backend,
            ratio: 10,
            floor: 0,
            writeback: if writeback {
                Some(Writeback {
                    floor: 10_000,
                    ratio: 25_000,
                })
            } else {
                None
            },
        }
    }
}
/// One CPU's contribution to one target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy<'a> {
    /// Low-latency or compute curve.
    pub latency: Table<'a>,
    /// Optional curve when both latency tests fail.
    pub base: Option<Table<'a>>,
    /// None for the compute governor.
    pub filter: Option<Filter>,
    /// Ignore CPUs at or below this sleep depth, zero disables.
    pub idle_depth: u8,
}

/// Per-sample governor result.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Decision {
    /// Requested output, zero withdraws demand.
    pub target: u32,
    /// Effective CPU rate in kHz.
    pub core_khz: u32,
    /// Instructions per miss, or instructions if no misses.
    pub ratio: u64,
    /// Measured stall fraction in basis points.
    pub stall_bp: u32,
    /// Measured writeback fraction in basis points.
    pub writeback_bp: u32,
    /// Whether the low-latency curve was selected.
    pub latency: bool,
}

/// Effective rate in kHz. Legacy tables truncate to MHz at lookup.
/// The computed value saturates for inconsistent counter snapshots.
#[inline]
#[must_use]
pub fn frequency(cycles: u64, elapsed_us: u64) -> u32 {
    scaled(cycles, elapsed_us, 1000)
}
#[inline]
fn scaled(value: u64, denom: u64, scale: u32) -> u32 {
    if denom == 0 {
        return 0;
    }
    match value.checked_mul(u64::from(scale)) {
        Some(n) => (n / denom).min(u64::from(u32::MAX)) as u32,
        None => scaled_wide(value, denom, scale),
    }
}
/// [`scaled`] where the product needs more than 64 bits.
pub(crate) fn scaled_wide(value: u64, denom: u64, scale: u32) -> u32 {
    let n = u128::from(value) * u128::from(scale);
    (n / u128::from(denom)).min(u128::from(u32::MAX)) as u32
}
/// Normalize a counter ratio to basis points. Zero for no opportunities.
#[must_use]
#[inline]
pub fn fraction(value: u64, total: u64) -> u32 {
    scaled(value, total, 10_000)
}
impl Policy<'_> {
    /// Evaluate a single CPU at the end of a sample window.
    /// linux: devfreq_memlat_get_freq, devfreq_dsulat_get_freq,
    /// gs_governor_memlat_compute_freq, gs_governor_dsulat_compute_freq.
    #[inline]
    pub fn evaluate(self, sample: Sample) -> Result<Decision> {
        if self.base.is_some_and(|b| b.rule() != self.latency.rule())
            || self
                .filter
                .is_some_and(|f| f.floor > 10_000 || f.writeback.is_some_and(|w| w.floor > 10_000))
        {
            return Err(Invalid::Config.into());
        }
        let d = sample.delta;
        if self.idle_depth != 0 && sample.idle >= self.idle_depth
            || d.cycles == 0
            || sample.elapsed_us == 0
        {
            return Ok(Decision::default());
        }
        let core_khz = frequency(d.cycles, sample.elapsed_us);
        let mut out = Decision {
            core_khz,
            latency: true,
            ..Decision::default()
        };
        if let Some(f) = self.filter {
            let inst = d.instructions.ok_or(Invalid::Events)?;
            let misses = match f.cache {
                Cache::L2 => d.l2,
                Cache::L3 => d.l3,
            }
            .ok_or(Invalid::Events)?;
            let stall = match f.stall {
                Stall::Backend => d.stall.unwrap_or(d.cycles),
                Stall::Memory => d.memory_stall.ok_or(Invalid::Events)?,
            };
            out.stall_bp = fraction(stall, d.cycles);
            out.ratio = inst.checked_div(misses).unwrap_or(inst);
            out.latency = out.ratio <= u64::from(f.ratio) && out.stall_bp >= u32::from(f.floor);
            if let Some(w) = f.writeback {
                let writes = d.writeback.ok_or(Invalid::Events)?;
                let access = d.access.ok_or(Invalid::Events)?;
                out.writeback_bp = fraction(writes, access);
                out.latency |= access != 0
                    && out.writeback_bp >= u32::from(w.floor)
                    && out.ratio <= u64::from(w.ratio);
            }
        }
        out.target = if out.latency {
            self.latency.lookup(core_khz)
        } else {
            self.base.map_or(0, |t| t.lookup(core_khz))
        };
        Ok(out)
    }
}
/// Take the strongest request across CPUs and clusters. Each CPU may
/// carry different thresholds or curves. Offline CPUs contribute nothing.
#[inline]
pub fn aggregate<'a>(cpus: impl IntoIterator<Item = (Policy<'a>, Option<Sample>)>) -> Result<u32> {
    let mut peak = 0;
    for (policy, sample) in cpus {
        if let Some(sample) = sample {
            peak = peak.max(policy.evaluate(sample)?.target);
        }
    }
    Ok(peak)
}
