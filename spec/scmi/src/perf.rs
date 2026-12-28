//! Performance protocol: operating points of domains such as a CPU
//! cluster. linux: perf.c.
use crate::{Name, Version, front};

/// Protocol number.
pub const PROTOCOL: u8 = 0x13;
/// Attributes of a domain.
pub const DOMAIN_ATTRIBUTES: u8 = 3;
/// Levels of a domain, some at a time.
pub const DESCRIBE_LEVELS: u8 = 4;
/// Set the highest and lowest level.
pub const LIMITS_SET: u8 = 5;
/// Read them.
pub const LIMITS_GET: u8 = 6;
/// Set the level.
pub const LEVEL_SET: u8 = 7;
/// Read the level.
pub const LEVEL_GET: u8 = 8;
/// Report changed limits.
pub const NOTIFY_LIMITS: u8 = 9;
/// Report a changed level.
pub const NOTIFY_LEVEL: u8 = 0xa;
/// Where the fast channel of a message is.
pub const DESCRIBE_FAST_CHANNEL: u8 = 0xb;

/// Unit of [`Level::power`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerScale {
    /// Only comparable within the platform.
    Abstract,
    /// Milliwatts.
    Milliwatts,
    /// Microwatts, from version 3.
    Microwatts,
}
/// Protocol attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attributes {
    /// Number of domains.
    pub domains: u16,
    /// Unit of power.
    pub power: PowerScale,
}
impl Attributes {
    /// Decode the reply. linux: `scmi_perf_attributes_get()`.
    #[must_use]
    pub fn parse(reply: &[u32], version: Version) -> Option<Self> {
        let [v] = front(reply)?;
        let power = if v & 1 << 17 != 0 && version.major() >= 3 {
            PowerScale::Microwatts
        } else if v & 1 << 16 != 0 {
            PowerScale::Milliwatts
        } else {
            PowerScale::Abstract
        };
        Some(Self {
            domains: v as u16,
            power,
        })
    }
}
/// Attributes of a domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    /// The limits can be set.
    pub set_limits: bool,
    /// The level can be set.
    pub set_level: bool,
    /// Fast channels exist for some messages.
    pub fast_channels: bool,
    /// Messages carry [`Level::index`] in place of [`Level::perf`].
    pub indexed: bool,
    /// Least microseconds between two requests.
    pub rate_limit_us: u32,
    /// Frequency at `sustained_level`, or zero.
    pub sustained_khz: u32,
    /// Highest level for a long time, or zero.
    pub sustained_level: u32,
    /// Name.
    pub name: Name,
}
impl Domain {
    /// Words of the reply.
    pub const WORDS: usize = 8;
    /// Decode the reply. linux: `scmi_perf_domain_attributes_get()`.
    #[must_use]
    pub fn parse(reply: &[u32], version: Version) -> Option<Self> {
        let r: [u32; Self::WORDS] = front(reply)?;
        let has = |bit: u32| r[0] & 1 << bit != 0;
        Some(Self {
            set_limits: has(31),
            set_level: has(30),
            fast_channels: has(27),
            indexed: has(25) && version.major() >= 4,
            rate_limit_us: r[1] & 0xf_ffff,
            sustained_khz: r[2],
            sustained_level: r[3],
            name: Name::from_words([r[4], r[5], r[6], r[7]]),
        })
    }
    /// Frequency of a level in Hz. Without a sustained level the
    /// performance value is taken as kHz, as Linux does.
    /// linux: `scmi_dvfs_device_opps_add()`.
    #[must_use]
    pub const fn hz(&self, level: &Level) -> u64 {
        if self.indexed {
            return level.khz as u64 * 1000;
        }
        let factor = if self.sustained_khz == 0 || self.sustained_level == 0 {
            1000
        } else {
            self.sustained_khz as u64 * 1000 / self.sustained_level as u64
        };
        (level.perf as u64).saturating_mul(factor)
    }
    /// The value for a level in messages.
    #[must_use]
    pub const fn value(&self, level: &Level) -> u32 {
        if self.indexed {
            level.index
        } else {
            level.perf
        }
    }
}
/// An operating point.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Level {
    /// Performance, comparable within the domain.
    pub perf: u32,
    /// Power in [`Attributes::power`].
    pub power: u32,
    /// Time to change to this level.
    pub latency_us: u16,
    /// Frequency, from version 4, else zero.
    pub khz: u32,
    /// Index, from version 4, else zero.
    pub index: u32,
}
/// One reply to [`DESCRIBE_LEVELS`].
#[derive(Clone, Copy, Debug)]
pub struct Levels<'a> {
    entries: &'a [u32],
    size: usize,
    /// Levels that come after these.
    pub remaining: u16,
}
impl<'a> Levels<'a> {
    /// Decode the reply. `None` if it is shorter than its count says.
    #[must_use]
    pub fn parse(reply: &'a [u32], version: Version) -> Option<Self> {
        let (head, rest) = reply.split_first()?;
        let size = if version.major() >= 4 { 5 } else { 3 };
        let entries = rest.get(..usize::from(*head as u16) * size)?;
        Some(Self {
            entries,
            size,
            remaining: (head >> 16) as u16,
        })
    }
    /// The levels of this reply.
    pub fn iter(&self) -> impl ExactSizeIterator<Item = Level> + use<'a> {
        self.entries.chunks_exact(self.size).map(|e| Level {
            perf: e[0],
            power: e[1],
            latency_us: e[2] as u16,
            khz: e.get(3).copied().unwrap_or(0),
            index: e.get(4).copied().unwrap_or(0),
        })
    }
}
/// A change that the platform reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// New limits of a domain.
    Limits {
        /// Domain.
        domain: u32,
        /// Highest level.
        max: u32,
        /// Lowest level.
        min: u32,
    },
    /// New level of a domain.
    Level {
        /// Domain.
        domain: u32,
        /// Level.
        level: u32,
    },
}
impl Event {
    /// Decode a notification. linux: `scmi_perf_fill_custom_report()`.
    #[must_use]
    pub fn parse(message: u8, payload: &[u32]) -> Option<Self> {
        match message {
            0 => {
                let [_, domain, max, min] = front(payload)?;
                Some(Self::Limits { domain, max, min })
            }
            1 => {
                let [_, domain, level] = front(payload)?;
                Some(Self::Level { domain, level })
            }
            _ => None,
        }
    }
}
