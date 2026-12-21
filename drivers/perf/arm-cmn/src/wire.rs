//! CI-700 PMU events, DTM inputs and global rollover arithmetic.
//! linux: arm_cmn_event_attrs, arm_cmn_event_init and arm_cmn_event_add.
use crate::{
    Invalid, Kind, Result,
    regs::{CC_INIT, COUNTER_INIT},
};

/// One countable signal at a node, using the CI-700 event numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selector {
    /// Effective node class after resolving aliases and combined nodes.
    pub kind: Kind,
    /// Per-class event ID.
    pub event: u8,
    /// DVM or HN-F occupancy filter, zero for other events.
    pub occupancy: u8,
}

impl Selector {
    /// linux: arm_cmn_filter_sel(). Other filter banks belong to CMN-700.
    #[must_use]
    pub const fn filtered(self) -> bool {
        matches!((self.kind, self.event), (Kind::Dn, 12) | (Kind::Hnf, 15))
    }
    /// Signals exposed by the CI-700 Linux event table. Crosspoint
    /// connectivity and virtual channel counts are discovered separately.
    #[must_use]
    pub const fn valid(self) -> bool {
        let e = self.event;
        if self.filtered() {
            return self.occupancy <= if matches!(self.kind, Kind::Dn) { 2 } else { 4 };
        }
        if self.occupancy != 0 {
            return false;
        }
        match self.kind {
            Kind::Dn => matches!(e, 1..=11),
            Kind::Hnf => matches!(e, 1..=0x22),
            Kind::Hni => matches!(e, 0x20..=0x32),
            Kind::Hnp => matches!(e,1..=9|0x11..=0x16),
            Kind::Xp => e & 3 != 0,
            Kind::Sbsx => matches!(e,1..=6|0x11..=0x17|0x21..=0x25),
            Kind::Rni => matches!(e, 1..=0x16),
            Kind::Mtsx => matches!(e, 1..=12),
            Kind::Cxra => matches!(e, 1..=0x15),
            Kind::Cxha => matches!(e, 0x21..=0x2d),
            Kind::Ccra => matches!(e, 0x41..=0x5a),
            Kind::Ccha => matches!(e, 0x61..=0x84),
            Kind::Ccla => matches!(e, 0x21..=0x2b),
            _ => false,
        }
    }
    /// Crosspoint activity. Interfaces 0–3 are east, west, north and south.
    /// Interfaces 4–7 are device ports. Channels 0–7 select REQ, RSP, SNP,
    /// DAT, PUB, RSP2, DAT2 and REQ2. Signals 1–3 count valid, stalled
    /// and partial data flits respectively.
    pub const fn crosspoint(interface: u8, channel: u8, signal: u8) -> Option<Self> {
        if interface > 7 || channel > 7 || signal == 0 || signal > 3 {
            return None;
        }
        Some(Self {
            kind: Kind::Xp,
            event: (channel << 5) | (interface << 2) | signal,
            occupancy: 0,
        })
    }
}
/// Flit direction as seen by the crosspoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Into the fabric.
    Up,
    /// Toward the attached device.
    Down,
}

/// Count flits that match a hardware comparator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Watchpoint {
    /// Direction to monitor.
    pub direction: Direction,
    /// Local device interface 0 through 5.
    pub port: u8,
    /// Channel select field.
    pub channel: u8,
    /// Use the second comparator in the pair.
    pub second: bool,
    /// Invert the comparison.
    pub exclusive: bool,
    /// Pair tag from 1 to 15, or 0 for independent comparisons.
    pub combine: u8,
    /// Hardware comparator value.
    pub value: u64,
    /// Hardware comparator mask.
    pub mask: u64,
}

impl Watchpoint {
    /// DTM comparator index. The pair in a given direction is adjacent.
    #[must_use]
    pub const fn index(self) -> u8 {
        (if matches!(self.direction, Direction::Up) {
            0
        } else {
            2
        }) + self.second as u8
    }
    /// linux: arm_cmn_wp_config(). Reject values that would alias another port or tag.
    pub const fn config(self) -> Option<u32> {
        if self.port >= 6 || self.channel >= 8 || self.combine >= 16 {
            return None;
        }
        let p = self.port as u32;
        Some(
            (p & 1)
                | ((p >> 1) << 17)
                | ((self.channel as u32) << 1)
                | ((self.second as u32) << 4)
                | ((self.exclusive as u32) << 8)
                | (((self.combine != 0 && !self.second) as u32) << 9),
        )
    }
}
/// One measurement. A missing node selects every applicable node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Global cycle counter in one DTC, or the first available one.
    Cycles(Option<u8>),
    /// Aggregate a node signal, optionally limited by routing ID.
    Node {
        /// Event source.
        selector: Selector,
        /// Routing ID, independent of the node's logical ID.
        node: Option<u16>,
    },
    /// Count matching traffic. Does not export trace data.
    Watch {
        /// Flit comparator.
        watch: Watchpoint,
        /// Optional crosspoint routing ID.
        node: Option<u16>,
    },
}
impl Event {
    /// Count a class-wide event with its default filter.
    #[must_use]
    pub const fn all(kind: Kind, event: u8) -> Self {
        Self::Node {
            selector: Selector {
                kind,
                event,
                occupancy: 0,
            },
            node: None,
        }
    }
    /// Decode Linux perf config, config1 and config2. Reject reserved
    /// bits instead of silently redirecting the measurement.
    pub fn parse([cfg, value, mask]: [u64; 3]) -> Result<Self> {
        let kind = cfg as u16;
        let event = ((cfg >> 16) & 0x7ff) as u16;
        let attr = ((cfg >> 27) & 15) as u8;
        let node = (cfg & (1 << 31) != 0).then_some((cfg >> 32) as u16);
        if node.is_none() && (cfg >> 32) as u16 != 0 {
            return Err(Invalid::Event.into());
        }
        let result = if kind == 0x7770 {
            if cfg >> 58 != 0 {
                return Err(Invalid::Event.into());
            }
            let direction = match event {
                0 => Direction::Up,
                2 => Direction::Down,
                _ => return Err(Invalid::Event.into()),
            };
            let watch = Watchpoint {
                direction,
                port: ((cfg >> 48) & 7) as u8,
                channel: ((cfg >> 51) & 31) as u8,
                second: cfg & (1 << 56) != 0,
                exclusive: cfg & (1 << 57) != 0,
                combine: attr,
                value,
                mask,
            };
            Self::Watch { watch, node }
        } else if cfg >> 48 != 0 || value != 0 || mask != 0 {
            return Err(Invalid::Event.into());
        } else if cfg == 3 {
            Self::Cycles(None)
        } else {
            Self::Node {
                selector: Selector {
                    kind: Kind::parse(kind),
                    event: u8::try_from(event).map_err(|_| Invalid::Event)?,
                    occupancy: attr,
                },
                node,
            }
        };
        result.validate()?;
        Ok(result)
    }
    pub(crate) fn validate(self) -> Result<()> {
        match self {
            Self::Node { selector, .. } if !selector.valid() => Err(Invalid::Event.into()),
            Self::Watch { watch, .. } if watch.config().is_none() => Err(Invalid::Event.into()),
            _ => Ok(()),
        }
    }
}

/// Split a node ID into (port, device) using this XP's connected port mask.
/// linux: arm_cmn_nid(), arm_cmn_discover().
#[must_use]
pub const fn endpoint(id: u16, ports: u8, single: bool) -> (u8, u8) {
    let n = id as u8;
    if single {
        ((n >> 2) & 7, n & 3)
    } else if ports > 3 {
        ((n >> 1) & 3, n & 1)
    } else {
        ((n >> 2) & 1, n & 3)
    }
}
/// Input mux base for a device. Add lane 0 to 3 to choose the output.
pub const fn input(port: u8, dev: u8, multi: bool) -> Option<u8> {
    if port >= 6 || dev >= 4 {
        return None;
    }
    let p = if multi { port % 2 } else { port };
    Some(0x10 + (p << 4) + (dev << 2))
}
/// Pack one local-to-global pairing in DTM_PMU_CONFIG. The enable
/// bit is shared and set separately.
pub const fn pairing(lane: u8, source: u8, global: u8) -> Option<u64> {
    if lane >= 4 || global >= 8 {
        return None;
    }
    Some(
        1 << (4 + lane)
            | ((global as u64) << (16 + lane * 4))
            | ((source as u64) << (32 + lane * 8)),
    )
}
/// Difference from a half-period preload in a 40-bit cycle counter.
#[must_use]
pub const fn cycles(raw: u64) -> u64 {
    raw.wrapping_sub(CC_INIT) & (CC_INIT * 2 - 1)
}
/// Contribution of local rollovers to a global sample, modulo 2^48.
/// Add to the wrapping difference of the corresponding 16-bit sums.
#[must_use]
pub const fn carries(raw: u32) -> u64 {
    (raw.wrapping_sub(COUNTER_INIT) as u64) << 16
}
