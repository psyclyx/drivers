//! Validated attribute selection, independent of MMIO.
use crate::{Invalid, Result, Unsupported, regs as r};
use hw::Reg;

/// Number of streams in one bank.
pub const STREAMS: usize = 128;
/// Select one stream. Out-of-range indices select none.
#[inline]
pub const fn stream(index: u8) -> u128 {
    if index < 128 { 1 << index } else { 0 }
}
/// Select a contiguous prefix of up to 128 streams. Larger counts are invalid.
#[inline]
pub const fn prefix(count: u8) -> u128 {
    match count {
        128 => u128::MAX,
        0..=127 => stream(count) - 1,
        _ => 0,
    }
}

/// Source of the table index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// Stream index fixed by the IP.
    Clamp = 0,
    /// Context index selected by the client.
    Client = 1,
}
impl Mode {
    /// Decode SSMT_CFG.
    pub fn decode(value: u32) -> Result<Self> {
        match value {
            0 => Ok(Self::Clamp),
            1 => Ok(Self::Client),
            v => Err(Unsupported::Mode(v).into()),
        }
    }
}

/// Base of the supplied MMIO view.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Aperture {
    /// Full window, with readable CFG.
    Full,
    /// Two VID banks with previously determined mode.
    Identity(Mode),
    /// Five cache routing banks.
    Cache,
}
impl Aperture {
    /// Minimum length in bytes including every possible stream.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Full => 0x4a00,
            Self::Identity(_) => 0x400,
            Self::Cache => 0xa00,
        }
    }
}

/// Non-overlapping dword banks in programming order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Field {
    /// Read transactions, virtual ID.
    ReadVid,
    /// Write transactions, virtual ID.
    WriteVid,
    /// Physical system cache partition for reads.
    ReadPid,
    /// Physical system cache partition for writes.
    WritePid,
    /// AXI cache policy.
    AxCache,
    /// Read allocation override.
    ReadAllocate,
    /// Write allocation override.
    WriteAllocate,
}
impl Field {
    /// All fields in programming order.
    pub const ALL: [Self; 7] = [
        Self::ReadVid,
        Self::WriteVid,
        Self::ReadPid,
        Self::WritePid,
        Self::AxCache,
        Self::ReadAllocate,
        Self::WriteAllocate,
    ];

    /// Register for one field of a hardware stream.
    #[inline]
    pub const fn reg(self, aperture: Aperture, index: u8) -> Option<Reg<u32>> {
        if index >= 128 {
            return None;
        }
        let base = match (aperture, self) {
            (Aperture::Full, Self::ReadVid) => r::VID_R,
            (Aperture::Full, Self::WriteVid) => r::VID_W,
            (Aperture::Full, Self::ReadPid) => r::PID_R,
            (Aperture::Full, Self::WritePid) => r::PID_W,
            (Aperture::Full, Self::AxCache) => r::AXCACHE,
            (Aperture::Full, Self::ReadAllocate) => r::ALLOC_R,
            (Aperture::Full, Self::WriteAllocate) => r::ALLOC_W,
            (Aperture::Identity(_), Self::ReadVid) => r::ID_VID_R,
            (Aperture::Identity(_), Self::WriteVid) => r::ID_VID_W,
            (Aperture::Cache, Self::ReadPid) => r::CACHE_PID_R,
            (Aperture::Cache, Self::WritePid) => r::CACHE_PID_W,
            (Aperture::Cache, Self::AxCache) => r::CACHE_AXCACHE,
            (Aperture::Cache, Self::ReadAllocate) => r::CACHE_ALLOC_R,
            (Aperture::Cache, Self::WriteAllocate) => r::CACHE_ALLOC_W,
            _ => return None,
        };
        Some(base.at(index as usize, 4))
    }
}

/// Source of one field. Pass-through uses bit 31 of the relevant
/// register. The hardware client's transaction supplies that attribute.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Setting {
    /// Leave this field untouched.
    #[default]
    Keep,
    /// Take the value from the client transaction.
    Pass,
    /// Explicit physical partition or override.
    Fixed(u8),
}
impl Setting {
    /// Register value, absent when no change was requested. Validate the
    /// combination with [`Config::check`] before using it.
    pub const fn word(self) -> Option<u32> {
        match self {
            Self::Keep => None,
            Self::Pass => Some(1 << 31),
            Self::Fixed(n) => Some(n as u32),
        }
    }
}

/// Selected fields for a set of streams.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Policy {
    /// Read transactions, virtual ID.
    pub read_vid: Setting,
    /// Write transactions, virtual ID.
    pub write_vid: Setting,
    /// Physical system cache partition for reads.
    pub read_pid: Setting,
    /// Physical system cache partition for writes.
    pub write_pid: Setting,
    /// AXI cache policy.
    pub axcache: Setting,
    /// Read allocation override.
    pub read_allocate: Setting,
    /// Write allocation override.
    pub write_allocate: Setting,
}

impl Policy {
    /// Select no fields. Use struct update syntax for sparse profiles.
    pub const KEEP: Self = Self {
        read_vid: Setting::Keep,
        write_vid: Setting::Keep,
        read_pid: Setting::Keep,
        write_pid: Setting::Keep,
        axcache: Setting::Keep,
        read_allocate: Setting::Keep,
        write_allocate: Setting::Keep,
    };
    /// Set the same virtual ID on reads and writes.
    pub const fn identity(source: Setting) -> Self {
        Self {
            read_vid: source,
            write_vid: source,
            ..Self::KEEP
        }
    }
    /// Set the same cache partition on reads and writes.
    pub const fn partition(source: Setting) -> Self {
        Self {
            read_pid: source,
            write_pid: source,
            ..Self::KEEP
        }
    }
    /// Forward the IP's per-transaction read and write allocations.
    pub const fn client_allocation() -> Self {
        Self {
            read_allocate: Setting::Pass,
            write_allocate: Setting::Pass,
            ..Self::KEEP
        }
    }
    /// Look up one selected field.
    #[inline]
    pub const fn get(self, field: Field) -> Setting {
        match field {
            Field::ReadVid => self.read_vid,
            Field::WriteVid => self.write_vid,
            Field::ReadPid => self.read_pid,
            Field::WritePid => self.write_pid,
            Field::AxCache => self.axcache,
            Field::ReadAllocate => self.read_allocate,
            Field::WriteAllocate => self.write_allocate,
        }
    }
}

/// One nonempty stream set and its attributes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rule {
    /// Bit set for each stream index.
    pub streams: u128,
    /// One or more fields to change.
    pub policy: Policy,
}

impl Rule {
    /// Construct one rule. Validation considers the entire request.
    pub const fn new(streams: u128, policy: Policy) -> Self {
        Self { streams, policy }
    }
}

/// Fields held by a controller or addressed by a validated update.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Coverage(pub(crate) [u128; 7]);
impl Coverage {
    /// Select no fields.
    pub const NONE: Self = Self([0; 7]);
    /// Set of streams touching this field.
    pub const fn streams(self, field: Field) -> u128 {
        self.0[field as usize]
    }
    /// Union of two selections.
    pub fn union(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] | other.0[i]))
    }
    /// Set difference.
    pub fn without(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] & !other.0[i]))
    }
}

/// Caller-owned subset of one physical SSMT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// MMIO view.
    pub aperture: Aperture,
    /// Streams or client indices assigned to this controller.
    pub streams: u128,
    /// Permitted fixed virtual IDs. Pass-through requires a trusted client.
    pub vids: u128,
    /// Permitted physical system cache partition IDs.
    pub pids: u64,
}

impl Config {
    /// Map a full SSMT containing both identity and cache fields.
    pub const fn full(streams: u128, vids: u128, pids: u64) -> Self {
        Self {
            aperture: Aperture::Full,
            streams,
            vids,
            pids,
        }
    }
    /// Map a cache-only window.
    pub const fn cache(streams: u128, pids: u64) -> Self {
        Self {
            aperture: Aperture::Cache,
            streams,
            vids: 0,
            pids,
        }
    }
    /// Map a VID-only window with caller-verified index mode.
    pub const fn identity(streams: u128, vids: u128, mode: Mode) -> Self {
        Self {
            aperture: Aperture::Identity(mode),
            streams,
            vids,
            pids: 0,
        }
    }
    /// Check stream ownership and restore-storage capacity.
    pub fn validate<const N: usize>(self) -> Result<()> {
        if N == 0 || N > STREAMS || self.streams == 0 || self.streams & !prefix(N as u8) != 0 {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
    fn value(self, field: Field, setting: Setting, mode: Option<Mode>) -> Result<()> {
        if field.reg(self.aperture, 0).is_none() {
            return Err(Unsupported::Aperture.into());
        }
        match (field, setting) {
            (Field::ReadVid | Field::WriteVid, Setting::Fixed(n)) if self.vids & stream(n) == 0 => {
                Err(Invalid::Vid(n).into())
            }
            (Field::ReadPid | Field::WritePid, Setting::Fixed(n))
                if n >= 64 || self.pids & (1 << n) == 0 =>
            {
                Err(Invalid::Pid(n).into())
            }
            (Field::AxCache, Setting::Fixed(n)) if n > 15 => Err(Invalid::Attribute(n).into()),
            (Field::ReadAllocate | Field::WriteAllocate, Setting::Fixed(n)) if n > 3 => {
                Err(Invalid::Attribute(n).into())
            }
            (Field::ReadVid | Field::WriteVid, Setting::Pass) if mode == Some(Mode::Client) => {
                Err(Unsupported::Policy.into())
            }
            (Field::AxCache, Setting::Pass) => Err(Unsupported::Policy.into()),
            _ => Ok(()),
        }
    }

    /// Preflight a complete rule set. Disjoint fields may share stream
    /// indices. A client-mode VID write requires a fixed context number.
    pub fn check(self, mode: Option<Mode>, rules: &[Rule]) -> Result<Coverage> {
        let mode = match self.aperture {
            Aperture::Identity(mode) => Some(mode),
            _ => mode,
        };
        let mut owned = Coverage::NONE;
        for rule in rules {
            if rule.streams == 0 || rule.streams & !self.streams != 0 {
                return Err(Invalid::Streams.into());
            }
            let mut changed = false;
            for field in Field::ALL {
                let value = rule.policy.get(field);
                if value == Setting::Keep {
                    continue;
                }
                self.value(field, value, mode)?;
                let mask = &mut owned.0[field as usize];
                if *mask & rule.streams != 0 {
                    return Err(Invalid::Overlap.into());
                }
                *mask |= rule.streams;
                changed = true;
            }
            if !changed {
                return Err(Invalid::Empty.into());
            }
        }
        Ok(owned)
    }
}
