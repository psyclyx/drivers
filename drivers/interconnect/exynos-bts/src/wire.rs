//! Scenario selection, latency and hardware fields.
use crate::{Error, Invalid, Result};
/// One value per transfer direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pair<T> {
    /// Reads.
    pub read: T,
    /// Writes.
    pub write: T,
}
impl<T: Copy> Pair<T> {
    /// Same setting in both directions.
    pub const fn both(value: T) -> Self {
        Self {
            read: value,
            write: value,
        }
    }
    /// Transform each direction.
    pub fn map<U>(self, mut f: impl FnMut(T) -> U) -> Pair<U> {
        Pair {
            read: f(self.read),
            write: f(self.write),
        }
    }
}
/// Blocking thresholds for one direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Queue full.
    pub full: u16,
    /// Queue busy.
    pub busy: u16,
    /// Per-class maxima.
    pub max: [u16; 2],
}

impl Limits {
    /// Register defaults from bts_parse_setting.
    pub const OPEN: Self = Self {
        full: u16::MAX,
        busy: u16::MAX,
        max: [u16::MAX; 2],
    };
    /// Two adjacent 16-bit thresholds.
    pub const fn maxima(self) -> u32 {
        self.max[0] as u32 | ((self.max[1] as u32) << 16)
    }
}
/// Queue timeout control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Urgent {
    /// Internal urgency.
    pub enabled: bool,
    /// External urgency.
    pub external: bool,
    /// Cycles in units of 16 bus clocks.
    pub threshold: Pair<u8>,
}

/// IP shaper scenario.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ip {
    /// AXI priorities, bypass with `None`.
    pub qos: Option<Pair<u8>>,
    /// Upper limits per direction, zero requests the maximum.
    pub outstanding: Pair<u16>,
    /// Timeout class.
    pub urgent: Urgent,
    /// Backpressure limits.
    pub blocking: Option<Pair<Limits>>,
}

impl Ip {
    /// Defaults from bts_parse_setting without bypass, urgency or blocking.
    pub const LINUX: Self = Self {
        qos: Some(Pair::both(4)),
        outstanding: Pair::both(u16::MAX),
        urgent: Urgent {
            enabled: false,
            external: false,
            threshold: Pair::both(255),
        },
        blocking: None,
    };
    /// Hardware representation after field saturation and latency selection.
    pub fn effective(mut self, latency: Latency) -> Self {
        self.qos = self.qos.map(|p| p.map(|v| v.min(15)));
        self.outstanding = self.outstanding.map(|v| if v == 0 { u16::MAX } else { v });
        self.urgent.threshold.read = latency.threshold(self.urgent.threshold.read);
        self
    }
}
/// SCI port one and optional core QoS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sci {
    /// Two-bit priorities, both zero disables the override.
    pub qos: Option<Pair<u8>>,
    /// Read and write limits, zero requests the maximum.
    pub outstanding: Pair<u8>,
}

impl Sci {
    /// Limits from set_scibts_mo. Port zero stays disabled.
    pub const fn ports(self) -> u32 {
        let Pair { read, write } = self.outstanding;
        let r = if read == 0 { 255 } else { read };
        let w = if write == 0 { 255 } else { write };
        ((r as u32) << 16) | ((w as u32) << 24)
    }
    /// Priority fields from set_scibts_qos.
    pub fn core(self) -> Option<u32> {
        self.qos
            .map(|p| u32::from(p.write.min(3)) | (u32::from(p.read.min(3)) << 2))
    }
}
/// Urgent read request in physical time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Latency {
    /// Running bus clock in MHz.
    pub bus1_mhz: u32,
    /// Maximum latency in ns, zero releases.
    pub ns: u32,
}

impl Latency {
    /// Keep the scenario setting.
    pub const NONE: Self = Self { bus1_mhz: 0, ns: 0 };
    /// linux: bts_cal_urgent_lat_threshold, bts_update_urgent_lat_req.
    pub const fn threshold(self, cap: u8) -> u8 {
        let n = self.ns as u64 * self.bus1_mhz as u64 / 16_000;
        if n == 0 || n > cap as u64 {
            cap
        } else {
            n as u8
        }
    }
}
/// Each mapped aperture has exactly one register layout. An absent
/// scenario entry falls back to entry zero. An absent default leaves the
/// firmware setting untouched.
#[derive(Clone, Copy, Debug)]
pub enum Config<'a> {
    /// IP QoS, outstanding transfers, urgency and blocking.
    Ip(&'a [Option<Ip>]),
    /// Core monitor with high and immediate thresholds.
    Trex,
    /// SCI port one and an optional second core register window.
    Sci(&'a [Option<Sci>]),
    /// Memory scheduler busy threshold.
    Smc(Pair<u8>),
    /// Maximum queue thresholds.
    Busc(Pair<u16>),
    /// Internal virtual channel assignment.
    Internal,
}
impl Config<'_> {
    /// Memory scheduler setting from init_smcqbusy.
    pub const SMC: Self = Self::Smc(Pair::both(4));
    /// Queue sizes from init_qmax.
    pub const BUSC: Self = Self::Busc(Pair {
        read: 0x60,
        write: 0x30,
    });
    /// Required mapping size in bytes, excluding the optional 8-byte SCI QoS window.
    pub const fn span(self) -> usize {
        match self {
            Self::Ip(_) => 0x58,
            Self::Trex => 0x2c,
            Self::Busc(_) => 8,
            _ => 4,
        }
    }
}
/// Shared scenario references. The base profile cannot be released.
pub struct Scenarios<const N: usize> {
    counts: [u32; N],
    top: usize,
}
impl<const N: usize> Scenarios<N> {
    /// Start with the default scenario enabled.
    pub const fn new() -> Result<Self> {
        if N == 0 {
            return Err(Error::Invalid(Invalid::Scenario));
        }
        let mut counts = [0; N];
        counts[0] = 1;
        Ok(Self { counts, top: 0 })
    }
    /// Highest active scenario.
    pub const fn top(&self) -> usize {
        self.top
    }
    /// Number of clients holding an index, including the base reference.
    pub fn references(&self, n: usize) -> Option<u32> {
        self.counts.get(n).copied()
    }
    /// Take a reference. Return whether active priorities changed.
    pub fn add(&mut self, n: usize) -> Result<bool> {
        let count = self
            .counts
            .get_mut(n)
            .ok_or(Error::Invalid(Invalid::Scenario))?;
        *count = count
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Scenario))?;
        let changed = n > self.top;
        self.top = self.top.max(n);
        Ok(changed)
    }
    /// Drop a reference and recompute the next highest priority.
    pub fn release(&mut self, n: usize) -> Result<bool> {
        let count = self
            .counts
            .get_mut(n)
            .ok_or(Error::Invalid(Invalid::Scenario))?;
        if n == 0 && *count == 1 {
            return Ok(false);
        }
        *count = count
            .checked_sub(1)
            .ok_or(Error::Invalid(Invalid::Scenario))?;
        if n == self.top && *count == 0 {
            self.top = self.counts[..n].iter().rposition(|v| *v > 0).unwrap_or(0);
            return Ok(true);
        }
        Ok(false)
    }
}
