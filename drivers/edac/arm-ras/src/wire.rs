//! Part identification and chip-specific record layouts.
//! Linux kryo_arm64_edac.c and debug-snapshot-utils.c.
use crate::{Result, Unsupported, regs::Status};
/// Private cache syndrome layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kryo {
    /// Two-bit way and encoded cache level.
    Silver,
    /// Four-bit way and one-hot location.
    Gold,
}

/// Exynos selector order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Order {
    /// Private core then shared unit.
    CoreDsu,
    /// Shared unit then separate first and second levels.
    DsuL1L2,
    /// Shared unit then private core.
    DsuCore,
}

/// Error register ownership.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Config {
    /// Program local counters, optionally also the shared cache.
    Kryo {
        /// Private cache encoding.
        cpu: Kryo,
        /// Own the shared SCU bank on this CPU.
        shared: bool,
    },
    /// Observe the banks already enabled by firmware.
    Exynos(Order),
}
const fn part(midr: u32) -> u16 {
    ((midr >> 4) & 0xfff) as u16
}
impl Config {
    /// Linux kryo_parse_l1_l2_cache_error.
    pub fn kryo(midr: u32, shared: bool) -> Result<Self> {
        let cpu = match part(midr) {
            0x803 | 0x805 | 0xd05 => Kryo::Silver,
            0x804 | 0xd0d | 0xd41 | 0xd44 => Kryo::Gold,
            p => return Err(Unsupported::Part(p).into()),
        };
        Ok(Self::Kryo { cpu, shared })
    }
    /// Linux dbg_snapshot_ecc_dump. MIDR alone does not establish
    /// permission to access these registers.
    pub fn exynos(midr: u32) -> Result<Self> {
        let order = match part(midr) {
            0xd05 | 0xd0b | 0xd41 | 0xd44 => Order::CoreDsu,
            0xd46 => Order::DsuL1L2,
            0xd4d | 0xd4e | 0xd80..=0xd82 => Order::DsuCore,
            p => return Err(Unsupported::Part(p).into()),
        };
        Ok(Self::Exynos(order))
    }
}
/// Hardware location of an error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// Private core.
    Core,
    /// DynamIQ shared unit.
    Dsu,
    /// First-level cache.
    L1,
    /// First-level instruction cache.
    Instruction,
    /// First-level data cache.
    Data,
    /// Second-level cache.
    L2,
    /// Second-level translation lookaside buffer.
    Tlb,
    /// Shared third-level cache.
    L3,
    /// Unrecognized selector or cache level.
    Unknown,
}

/// Primary error code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Syndrome {
    /// Internal data buffer.
    Buffer,
    /// Cache data RAM.
    CacheData,
    /// Cache tag or dirty RAM.
    CacheTag,
    /// TLB data parity.
    TlbData,
    /// TLB tag parity.
    TlbTag,
    /// External memory data value.
    Memory,
    /// Access response.
    Bus,
    /// Other SERR value.
    Other(u8),
}

impl From<Status> for Syndrome {
    #[inline]
    fn from(status: Status) -> Self {
        match status.get(Status::SERR) as u8 {
            2 => Self::Buffer,
            6 => Self::CacheData,
            7 => Self::CacheTag,
            8 => Self::TlbData,
            9 => Self::TlbTag,
            12 => Self::Memory,
            18 => Self::Bus,
            other => Self::Other(other),
        }
    }
}
/// Hardware action after capturing a valid record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ack {
    /// Leave it for the host to handle.
    Retain,
    /// Write back the latched status word.
    Status,
    /// Clear status and both miscellaneous registers.
    External,
}

/// Location and acknowledgement are determined together. Shared Kryo
/// bus responses stay latched. Exynos clears every nonzero SERR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decode {
    /// Affected unit.
    pub unit: Unit,
    /// Cache way if known.
    pub way: Option<u8>,
    /// Required acknowledgement.
    pub ack: Ack,
}
/// Decode one valid record. Unrecognized locations remain explicit.
#[must_use]
#[inline]
pub fn decode(cfg: Config, index: u16, status: Status, misc: u64) -> Decode {
    let way = ((misc >> 28) & 15) as u8;
    let code = status.get(Status::SERR);
    let level = (misc >> 1) & 7;
    match cfg {
        Config::Kryo { cpu, .. } if index == 0 => {
            let (unit, way) = match cpu {
                Kryo::Silver => (
                    match level {
                        0 => Unit::L1,
                        1 => Unit::L2,
                        _ => Unit::Unknown,
                    },
                    way >> 2,
                ),
                Kryo::Gold => (
                    match misc & 15 {
                        1 => Unit::Instruction,
                        4 => Unit::Data,
                        8 => Unit::L2,
                        2 => Unit::Tlb,
                        _ => Unit::Unknown,
                    },
                    way,
                ),
            };
            Decode {
                unit,
                way: Some(way),
                ack: Ack::Status,
            }
        }
        Config::Kryo { shared: true, .. } if index == 1 && level == 2 => Decode {
            unit: Unit::L3,
            way: Some(way),
            ack: if code == 0x12 {
                Ack::Retain
            } else {
                Ack::Status
            },
        },
        Config::Kryo { .. } => Decode {
            unit: Unit::Unknown,
            way: None,
            ack: Ack::Retain,
        },
        Config::Exynos(order) => {
            let unit = match (order, index) {
                (Order::CoreDsu, 0) | (Order::DsuCore, 1) => Unit::Core,
                (Order::CoreDsu, 1) | (Order::DsuCore | Order::DsuL1L2, 0) => Unit::Dsu,
                (Order::DsuL1L2, 1) => Unit::L1,
                (Order::DsuL1L2, 2) => Unit::L2,
                _ => Unit::Unknown,
            };
            Decode {
                unit,
                way: None,
                ack: if code == 0 {
                    Ack::Retain
                } else {
                    Ack::External
                },
            }
        }
    }
}
/// Full record retained by the caller, even if acknowledgement fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Error selector.
    pub index: u16,
    /// Raw syndrome and validity flags.
    pub status: Status,
    /// Valid address.
    pub address: Option<u64>,
    /// First miscellaneous payload.
    pub misc: Option<u64>,
    /// Second miscellaneous payload.
    pub misc1: Option<u64>,
    /// Layout-specific interpretation.
    pub decoded: Decode,
}

impl Report {
    /// Portable primary syndrome.
    #[inline]
    #[must_use]
    pub fn syndrome(self) -> Syndrome {
        self.status.into()
    }
    /// Status word written to acknowledge this record, if any.
    #[inline]
    #[must_use]
    pub const fn clear(self) -> Option<u64> {
        match self.decoded.ack {
            Ack::Retain => None,
            Ack::Status => Some(self.status.0),
            Ack::External => Some((self.status.0 & !0xffff) | 0x0330_0000),
        }
    }
}
