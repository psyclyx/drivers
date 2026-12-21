//! DBGC five-word command format. linux: exynos-bcm_dbg.h,
//! exynos-bcm_dbg.c event_ctrl through dump_addr_ctrl.
use crate::{Error, Fault, Invalid, Result, WORDS};
/// Eight event counters, plus the independent cycle counter.
pub const COUNTERS: usize = 8;
/// Seven-bit IP selector.
pub const MAX_IP: u8 = 128;
/// Direction bit on an event command.
pub const SET: u32 = 1 << 5;
/// Broadcast selection.
pub const ALL: u32 = 1 << 9;
/// Value bit on one-bit controls.
pub const ON: u32 = 1 << 7;
/// IPC type for event control.
pub const EVENT: u32 = 0;
/// Power-domain notification.
pub const POWER: u32 = 1;
/// Read one PPMU revision.
pub const VERSION: u32 = 3;
/// Sampling control.
pub const RUN: u32 = 2;
/// Timer period.
pub const PERIOD: u32 = 4;
/// Measurement mode.
pub const MODE: u32 = 5;
/// System suspend.
pub const STR: u32 = 9;
/// Firmware memory region.
pub const ADDRESS: u32 = 10;
/// Dump all accumulators.
pub const SNAPSHOT: u32 = 11;
/// Cycle monitor operating mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Periodic interval samples.
    Interval = 0,
    /// Stop after the first period.
    Once = 1,
    /// User-controlled sampling.
    Manual = 2,
    /// Live cumulative counters with explicit snapshots.
    Accumulator = 3,
}
impl Mode {
    /// Decode the three-bit mode field.
    pub const fn parse(n: u32) -> Option<Self> {
        match n {
            0 => Some(Self::Interval),
            1 => Some(Self::Once),
            2 => Some(Self::Manual),
            3 => Some(Self::Accumulator),
            _ => None,
        }
    }
}
/// Measurement period in microseconds.
#[must_use]
pub const fn period_valid(us: u32) -> bool {
    us >= 100 && us <= 1_000_000
}
/// One preset or explicit selector set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Events {
    /// Firmware preset index, zero for explicit selectors.
    pub index: u8,
    /// Counter selections, 0xff for unused slots.
    pub codes: [u8; COUNTERS],
}

impl Events {
    /// All slots unassigned.
    pub const DISABLED: Self = Self {
        index: 0,
        codes: [0xff; COUNTERS],
    };
    /// The two least-significant-first selector words.
    #[must_use]
    pub const fn pack(self) -> [u32; 2] {
        let [
            byte_a,
            byte_b,
            byte_c,
            byte_d,
            byte_e,
            byte_f,
            byte_g,
            byte_h,
        ] = self.codes;
        [
            u32::from_le_bytes([byte_a, byte_b, byte_c, byte_d]),
            u32::from_le_bytes([byte_e, byte_f, byte_g, byte_h]),
        ]
    }
    /// Decode the preset and both selector words.
    #[must_use]
    pub const fn unpack(index: u8, lo: u32, hi: u32) -> Self {
        let [byte_a, byte_b, byte_c, byte_d] = lo.to_le_bytes();
        let [byte_e, byte_f, byte_g, byte_h] = hi.to_le_bytes();
        Self {
            index,
            codes: [
                byte_a, byte_b, byte_c, byte_d, byte_e, byte_f, byte_g, byte_h,
            ],
        }
    }
}
/// Stream ID comparison or peak sample selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// Significant bits.
    pub mask: u32,
    /// Match value.
    pub value: u32,
    /// Participating counters.
    pub active: u8,
}

impl Filter {
    /// Do not filter or take maxima.
    pub const NONE: Self = Self {
        mask: 0,
        value: 0,
        active: 0,
    };
}
/// One auxiliary signal filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Other {
    /// Signal selector.
    pub kind: u8,
    /// Significant bits.
    pub mask: u8,
    /// Match value.
    pub value: u8,
}

impl Other {
    /// Disabled filter.
    pub const NONE: Self = Self {
        kind: 0,
        mask: 0,
        value: 0,
    };
    /// One 15-bit match.
    pub const fn pack(self) -> Result<u32> {
        if (self.kind | self.mask | self.value) > 31 {
            return Err(Error::Invalid(Invalid::Field));
        }
        Ok((self.kind as u32) << 10 | (self.mask as u32) << 5 | self.value as u32)
    }
    /// Unpack a comparison.
    #[must_use]
    pub const fn unpack(v: u32) -> Self {
        Self {
            kind: ((v >> 10) & 31) as u8,
            mask: ((v >> 5) & 31) as u8,
            value: (v & 31) as u8,
        }
    }
}
/// Auxiliary signal filters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Others {
    /// Two independent matches.
    pub filters: [Other; 2],
    /// Participating counters.
    pub active: u8,
}

impl Others {
    /// No auxiliary restrictions.
    pub const NONE: Self = Self {
        filters: [Other::NONE; 2],
        active: 0,
    };
}
/// Initial configuration common to every monitor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// Event selectors and optional predefined index.
    pub events: Events,
    /// Request ID comparison.
    pub ids: Filter,
    /// Other signal comparisons.
    pub others: Others,
    /// Peak counter selection.
    pub peaks: Filter,
}

impl Profile {
    /// Explicit counter codes without filters.
    #[must_use]
    pub const fn new(codes: [u8; COUNTERS]) -> Self {
        Self {
            events: Events { index: 0, codes },
            ids: Filter::NONE,
            others: Others::NONE,
            peaks: Filter::NONE,
        }
    }
    pub(crate) fn settings(self) -> [Value; 4] {
        let events = if self.events.index == 0 {
            Value::Events(self.events)
        } else {
            Value::Preset(self.events)
        };
        [
            events,
            Value::Ids(self.ids),
            Value::Others(self.others),
            Value::Peaks(self.peaks),
        ]
    }
}
/// Destination for an event configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// Every monitor.
    All,
    /// One monitor.
    Ip(u8),
}
impl Target {
    /// Encode a broadcast or one validated IP.
    pub const fn pack(self, n: u8) -> Result<u32> {
        if n != 0 && n <= MAX_IP {
            match self {
                Self::All => return Ok(ALL),
                Self::Ip(i) if i < n => return Ok((i as u32) << 10),
                Self::Ip(_) => {}
            }
        }
        Err(Error::Invalid(Invalid::Index))
    }
}
/// Per-IP controls.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Field {
    /// Predefined event format.
    Preset = 0,
    /// Explicit selectors.
    Events = 1,
    /// IP enable.
    Enabled = 3,
    /// Stream IDs.
    Ids = 6,
    /// Auxiliary filter signals.
    Others = 7,
    /// Sample IDs.
    Peaks = 8,
    /// User bits.
    User = 12,
}
/// Per-IP configuration and readback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Value {
    /// Predefined format.
    Preset(Events),
    /// Explicit selectors.
    Events(Events),
    /// Monitor gate.
    Enabled(bool),
    /// Stream ID filter.
    Ids(Filter),
    /// Auxiliary filter.
    Others(Others),
    /// Peak detection.
    Peaks(Filter),
    /// User mask and value.
    User(u32, u32),
}
impl Value {
    /// Changes permitted on a running monitor.
    #[must_use]
    pub const fn live(self) -> bool {
        !matches!(self, Self::Ids(_) | Self::Others(_))
    }
    /// Corresponding read selector.
    #[must_use]
    pub const fn field(self) -> Field {
        match self {
            Self::Preset(_) => Field::Preset,
            Self::Events(_) => Field::Events,
            Self::Enabled(_) => Field::Enabled,
            Self::Ids(_) => Field::Ids,
            Self::Others(_) => Field::Others,
            Self::Peaks(_) => Field::Peaks,
            Self::User(..) => Field::User,
        }
    }
    /// Encode a complete service message, without DBGC flags.
    pub fn set(self, target: Target, n: u8) -> Result<[u32; WORDS]> {
        let mut frame = [EVENT, SET | self.field() as u32 | target.pack(n)?, 0, 0, 0];
        match self {
            Self::Preset(events) | Self::Events(events) => {
                if events.index >= 7 {
                    return Err(Invalid::Field.into());
                }
                frame[1] |= u32::from(events.index) << 6;
                [frame[2], frame[3]] = events.pack();
            }
            Self::Enabled(v) => frame[1] |= u32::from(v) << 7,
            Self::Ids(f) | Self::Peaks(f) => {
                frame[2] = f.mask;
                frame[3] = f.value;
                frame[4] = u32::from(f.active);
            }
            Self::Others(o) => {
                frame[2] = o.filters[0].pack()? | (o.filters[1].pack()? << 16);
                frame[3] = u32::from(o.active);
            }
            Self::User(mask, value) => {
                frame[2] = mask;
                frame[3] = value;
            }
        }
        Ok(frame)
    }
}
impl Field {
    /// Query one monitor.
    pub fn get(self, ip: u8, n: u8) -> Result<[u32; WORDS]> {
        Ok([EVENT, self as u32 | Target::Ip(ip).pack(n)?, 0, 0, 0])
    }
    /// Read the returned fields of a checked event reply.
    pub fn value(self, [_, ctrl, lo, hi, active]: [u32; WORDS]) -> Result<Value> {
        if ctrl & 31 != self as u32 {
            return Err(Fault::Reply.into());
        }
        let event = Events::unpack(((ctrl >> 6) & 7) as u8, lo, hi);
        if matches!(self, Self::Preset | Self::Events) && event.index >= 7 {
            return Err(Fault::Reply.into());
        }
        let filter = Filter {
            mask: lo,
            value: hi,
            active: active as u8,
        };
        Ok(match self {
            Self::Preset => Value::Preset(event),
            Self::Events => Value::Events(event),
            Self::Enabled => Value::Enabled(ctrl & ON != 0),
            Self::Ids => Value::Ids(filter),
            Self::Peaks => Value::Peaks(filter),
            Self::User => Value::User(lo, hi),
            Self::Others => Value::Others(Others {
                filters: [Other::unpack(lo), Other::unpack(lo >> 16)],
                active: hi as u8,
            }),
        })
    }
}
/// Match the service type and preserve firmware error codes.
pub fn validate(kind: u32, reply: [u32; WORDS]) -> Result<()> {
    if reply[0] & 0x1fff != kind || reply[0] >> 16 != 0 {
        return Err(Fault::Reply.into());
    }
    let status = (reply[0] >> 13) as u8;
    if status != 0 {
        return Err(Fault::Service(status).into());
    }
    Ok(())
}
/// Send a power-domain index known to firmware, independent of the CAL ID.
pub fn power(domain: u8, on: bool) -> Result<[u32; WORDS]> {
    if domain >= 32 {
        return Err(Invalid::Index.into());
    }
    Ok([POWER, u32::from(domain) | (u32::from(on) << 6), 0, 0, 0])
}
/// Start or stop the monitor. Only a stop carries the host time.
#[must_use]
pub const fn run(enabled: bool, ns: u64) -> [u32; WORDS] {
    if enabled {
        [EVENT, RUN | SET | ON, 0, 0, 0]
    } else {
        [EVENT, RUN | SET, ns as u32, (ns >> 32) as u32, 0]
    }
}
