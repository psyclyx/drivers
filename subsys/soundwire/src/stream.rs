//! Frame and data port scheduling. linux: drivers/soundwire/stream.c.
use crate::{Bank, Number, Port, wire::Field};

/// Frame row encoding. Code 15 is reserved.
pub const ROWS: [u16; 24] = [
    48, 50, 60, 64, 75, 80, 125, 147, 96, 100, 120, 128, 150, 160, 250, 0, 192, 200, 240, 256, 72,
    144, 90, 180,
];

/// Frame shape, checked at construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame(u8);
impl Frame {
    /// Look up a row count and a column count.
    pub fn new(rows: u16, columns: u8) -> Option<Self> {
        if rows == 0 || !(2..=16).contains(&columns) || columns & 1 != 0 {
            return None;
        }
        let index = ROWS.iter().position(|n| *n == rows)?;
        Some(Self((index as u8) << 3 | (columns / 2 - 1)))
    }
    /// Parse the value of SCP_FRAMECTRL.
    pub const fn decode(byte: u8) -> Option<Self> {
        let row = byte >> 3;
        if row >= 24 || row == 15 {
            return None;
        }
        Some(Self(byte))
    }
    /// SCP_FRAMECTRL.
    pub const fn encode(self) -> u8 {
        self.0
    }
    /// Frame row count.
    pub const fn rows(self) -> u16 {
        ROWS[(self.0 >> 3) as usize]
    }
    /// Frame column count.
    pub const fn columns(self) -> u8 {
        ((self.0 & 7) + 1) * 2
    }
    /// Double-data-rate bit periods per frame.
    pub const fn bits(self) -> u16 {
        self.rows() * (self.columns() as u16)
    }
}
/// Encoded horizontal limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Horizontal {
    /// First column code.
    pub start: u8,
    /// Last column code.
    pub stop: u8,
}

impl Horizontal {
    /// DPN_HCTRL register.
    pub const fn encode(self) -> Option<u8> {
        if self.start > 15 || self.stop > 15 {
            return None;
        }
        Some(self.start << 4 | self.stop)
    }
}

/// Transport parameters of a port, independent of the enabled channels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Sample interval in bit periods, one through 65536.
    pub interval: u32,
    /// Offset one.
    pub offset: u8,
    /// Offset two, where implemented.
    pub offset2: Option<u8>,
    /// Horizontal limits on full data ports.
    pub horizontal: Option<Horizontal>,
    /// Word length in bits, one through 64, if programmable.
    pub word: Option<u8>,
    /// Block packing bit.
    pub packing: Option<bool>,
    /// Block group control.
    pub group: Option<u8>,
    /// Lane index.
    pub lane: Option<u8>,
    /// Write the sample interval high byte, including zero.
    pub full: bool,
}

impl Timing {
    /// Minimum set for a simple data port. Configure optional fields
    /// according to the capabilities of each end of the link.
    pub const fn new(interval: u32, offset: u8) -> Self {
        Self {
            interval,
            offset,
            offset2: None,
            horizontal: None,
            word: None,
            packing: None,
            group: None,
            lane: None,
            full: false,
        }
    }
    /// Encode the sample interval minus one, checking field width.
    pub const fn interval_code(self) -> Option<u16> {
        if self.interval == 0 || self.interval > if self.full { 65_536 } else { 256 } {
            return None;
        }
        Some((self.interval - 1) as u16)
    }
    /// Check all present fields.
    pub const fn valid(self) -> bool {
        if self.interval_code().is_none() {
            return false;
        }
        if let Some(horizontal) = self.horizontal
            && (!self.full || horizontal.encode().is_none())
        {
            return false;
        }
        if let Some(word) = self.word
            && (word == 0 || word > 64)
        {
            return false;
        }
        if let Some(group) = self.group
            && group > 3
        {
            return false;
        }
        if let Some(lane) = self.lane
            && lane > 7
        {
            return false;
        }
        true
    }
}
/// Enabled channels on one data port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Port number.
    pub port: Port,
    /// Bit mask of channels.
    pub channels: u8,
    /// Port transport parameters.
    pub timing: Timing,
}

impl Endpoint {
    /// Visit the register writes for a peripheral in one bank. A
    /// word-length write addresses an unbanked field and is skipped
    /// during mirroring. Only an endpoint in a checked schedule should
    /// reach this function.
    pub fn writes(self, bank: Bank, word: bool) -> impl Iterator<Item = (u16, u8)> {
        let t = self.timing;
        let p = self.port;
        let [lo, hi] = t.interval_code().unwrap_or(0).to_le_bytes();
        let reg = |f| p.register(bank, f);
        [
            Some((reg(Field::Channels), self.channels)),
            Some((reg(Field::IntervalLow), lo)),
            t.full.then_some((reg(Field::IntervalHigh), hi)),
            Some((reg(Field::Offset1), t.offset)),
            t.offset2.map(|n| (reg(Field::Offset2), n)),
            t.horizontal
                .and_then(Horizontal::encode)
                .map(|n| (reg(Field::Horizontal), n)),
            t.word
                .filter(|_| word)
                .map(|n| (p.word(), n.saturating_sub(1))),
            t.packing.map(|n| (reg(Field::Packing), u8::from(n))),
            t.group.map(|n| (reg(Field::Group), n)),
            t.lane.map(|n| (reg(Field::Lane), n)),
        ]
        .into_iter()
        .flatten()
    }
}
/// Audio direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// From manager to peripheral.
    Playback,
    /// From peripheral to manager.
    Capture,
}

/// Data representation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// Pulse density modulation.
    Pdm,
    /// Pulse code modulation.
    Pcm,
}

/// Channel assignment between one manager and one peripheral port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Path {
    /// Peripheral number.
    pub device: Number,
    /// Manager port and transport parameters.
    pub manager: Endpoint,
    /// Peripheral port and transport parameters.
    pub peripheral: Endpoint,
    /// Audio direction.
    pub direction: Direction,
    /// Data representation.
    pub protocol: Protocol,
    /// Peripheral implements DPN_PREPARECTRL and DPN_PREPARESTATUS.
    pub prepare: bool,
}

/// Schedule validation failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Invalid {
    /// Missing clock.
    Clock,
    /// Invalid timing parameters.
    Timing,
    /// Empty mask or different channel counts.
    Channels,
    /// Conflicting assignments on one manager port.
    Manager,
    /// Conflicting assignments on one peripheral port.
    Peripheral,
}

/// Validated assignment of channels to ports. The user allocates
/// bandwidth and chooses offsets, word lengths and lane capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Schedule<'a> {
    clock_hz: u32,
    frame: Frame,
    paths: &'a [Path],
}
impl<'a> Schedule<'a> {
    /// Validate all entries before touching the wire. Multiple paths may
    /// share a manager port with matching parameters and disjoint channels.
    /// The same rule applies to each peripheral port independently.
    /// Paths sharing both ports must preserve channel order across
    /// the two merged masks.
    pub fn new(clock_hz: u32, frame: Frame, paths: &'a [Path]) -> Result<Self, Invalid> {
        if clock_hz == 0 {
            return Err(Invalid::Clock);
        }
        for (i, p) in paths.iter().enumerate() {
            let (m, d) = (p.manager, p.peripheral);
            if !m.timing.valid() || !d.timing.valid() {
                return Err(Invalid::Timing);
            }
            if m.channels == 0 || m.channels.count_ones() != d.channels.count_ones() {
                return Err(Invalid::Channels);
            }
            for q in &paths[..i] {
                let different = p.direction != q.direction || p.protocol != q.protocol;
                if m.port == q.manager.port
                    && (different
                        || m.timing != q.manager.timing
                        || m.channels & q.manager.channels != 0)
                {
                    return Err(Invalid::Manager);
                }
                if p.device == q.device
                    && d.port == q.peripheral.port
                    && (different
                        || p.prepare != q.prepare
                        || d.timing != q.peripheral.timing
                        || d.channels & q.peripheral.channels != 0)
                {
                    return Err(Invalid::Peripheral);
                }
                if p.device == q.device
                    && d.port == q.peripheral.port
                    && m.port == q.manager.port
                    && !crate::route::ordered(
                        m.channels,
                        d.channels,
                        q.manager.channels,
                        q.peripheral.channels,
                    )
                {
                    return Err(Invalid::Channels);
                }
            }
        }
        Ok(Self {
            clock_hz,
            frame,
            paths,
        })
    }
    /// Physical wire clock, before the double data rate factor.
    pub const fn clock_hz(self) -> u32 {
        self.clock_hz
    }
    /// Active frame shape.
    pub const fn frame(self) -> Frame {
        self.frame
    }
    /// All paths, in programming order.
    pub const fn paths(self) -> &'a [Path] {
        self.paths
    }
    /// First occurrence of each manager port, with its merged channels.
    pub fn managers(self) -> impl Iterator<Item = (Endpoint, Direction, Protocol)> + 'a {
        self.paths.iter().enumerate().filter_map(move |(i, p)| {
            let mut e = p.manager;
            if self.paths[..i].iter().any(|q| q.manager.port == e.port) {
                return None;
            }
            for q in &self.paths[i + 1..] {
                if q.manager.port == e.port {
                    e.channels |= q.manager.channels;
                }
            }
            Some((e, p.direction, p.protocol))
        })
    }
    /// First occurrence of each peripheral port, with merged channels
    /// and the peripheral's preparation requirement.
    pub fn peripherals(self) -> impl Iterator<Item = (Number, Endpoint, bool)> + 'a {
        self.paths.iter().enumerate().filter_map(move |(i, p)| {
            let mut e = p.peripheral;
            let same = |q: &Path| q.device == p.device && q.peripheral.port == p.peripheral.port;
            if self.paths[..i].iter().any(same) {
                return None;
            }
            for q in &self.paths[i + 1..] {
                if same(q) {
                    e.channels |= q.peripheral.channels;
                }
            }
            Some((p.device, e, p.prepare))
        })
    }
}
