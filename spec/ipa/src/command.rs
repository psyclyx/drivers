//! IPA 4.x immediate commands. The opcode travels in the GSI TRE.
//! All payloads are little-endian and include the hardware's padding.
use crate::{Error, Ip, MAX_TAG, Result, fits};
use hw::{BusAddr, ByteSource};
/// Longest immediate payload, IPv4 NAT table initialization.
pub const MAX: usize = 40;
/// Filter or route table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Table {
    /// Per-endpoint filters.
    Filter(Ip),
    /// Routing table headers.
    Route(Ip),
}

impl Table {
    /// Firmware command number.
    pub const fn opcode(self) -> u16 {
        match self {
            Self::Filter(Ip::V4) => 3,
            Self::Filter(Ip::V6) => 4,
            Self::Route(Ip::V4) => 7,
            Self::Route(Ip::V6) => 8,
        }
    }
}
/// Pipeline synchronization option.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Clear {
    /// Hardware parser stage.
    Hardware = 0,
    /// Only the issuing source group.
    Source = 1,
    /// Complete packet pipeline.
    Full = 2,
}

/// Pipeline controls shared by masked writes and DMA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pipeline {
    /// Skip the pipeline barrier.
    pub skip: bool,
    /// Which part of the pipeline to wait for.
    pub clear: Clear,
}

impl Pipeline {
    /// Wait for the header processing stage.
    pub const HPS: Self = Self {
        skip: false,
        clear: Clear::Hardware,
    };
    /// Wait for the complete pipeline.
    pub const FULL: Self = Self {
        skip: false,
        clear: Clear::Full,
    };
    /// Unordered write.
    pub const SKIP: Self = Self {
        skip: true,
        clear: Clear::Hardware,
    };
    const fn bits(self) -> u16 {
        ((self.skip as u16) << 8) | ((self.clear as u16) << 9)
    }
    fn parse(opcode: u16) -> Result<Self> {
        let clear = match (opcode >> 9) & 3 {
            0 => Clear::Hardware,
            1 => Clear::Source,
            2 => Clear::Full,
            _ => return Err(Error::Opcode),
        };
        Ok(Self {
            skip: opcode & 0x100 != 0,
            clear,
        })
    }
}
/// Transfer between system and IPA local memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    /// System bus address.
    pub system: BusAddr,
    /// Local byte address.
    pub local: u16,
    /// Byte count.
    pub size: u16,
}

impl Region {
    /// Omit the hash part of a table without a hash region.
    pub const EMPTY: Self = Self {
        system: BusAddr(0),
        local: 0,
        size: 0,
    };
    /// Both address ranges fit without wrapping.
    pub const fn valid(self) -> bool {
        self.size != 0
            && self.system.0.checked_add(self.size as u64).is_some()
            && fits(self.local as u32, self.size as u32, 1 << 16)
    }
    fn table(self) -> Result<u64> {
        if self.size >= 4096 {
            return Err(Error::Range);
        }
        if !self.valid() && self != Self::EMPTY {
            return Err(Error::Address);
        }
        Ok(u64::from(self.size) | (u64::from(self.local) << 12))
    }
    const fn from_bits(system: BusAddr, bits: u64) -> Self {
        Self {
            system,
            local: (bits >> 12) as u16,
            size: (bits & 0xfff) as u16,
        }
    }
}
/// Source and destination of rule-table header initialization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Init {
    /// Protocol and table type.
    pub table: Table,
    /// Hashable rules.
    pub hash: Region,
    /// Linear rules.
    pub plain: Region,
}

/// Masked IPA register write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Write {
    /// Byte offset relative to IPA.
    pub offset: u32,
    /// Desired contents.
    pub value: u32,
    /// Bits to update.
    pub mask: u32,
    /// Pipeline synchronization.
    pub pipeline: Pipeline,
}

/// One IPA local memory DMA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dma {
    /// Source and destination.
    pub region: Region,
    /// Read from IPA into system memory.
    pub read: bool,
    /// Clear local memory after reading.
    pub clear: bool,
    /// Pipeline synchronization.
    pub pipeline: Pipeline,
}

/// Address in SRAM or system memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Location {
    /// Byte address.
    pub address: u64,
    /// Use local IPA memory.
    pub shared: bool,
}

impl Location {
    /// Select system memory.
    pub const fn system(address: BusAddr) -> Self {
        Self {
            address: address.0,
            shared: false,
        }
    }
    /// Select local memory.
    pub const fn local(offset: u32) -> Self {
        Self {
            address: offset as u64,
            shared: true,
        }
    }
}
/// Shared NAT and IPv6 connection tracking geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lookup {
    /// Hardware table number.
    pub table: u8,
    /// Base table.
    pub base: Location,
    /// Collision table.
    pub extra: Location,
    /// Base entry count excluding its reserved slot.
    pub entries: u16,
    /// Number of additional collision slots.
    pub collisions: u16,
}

impl Lookup {
    fn flags(self) -> Result<u64> {
        if self.table >= 8 || self.entries >= 4096 || self.collisions >= 1024 {
            return Err(Error::Range);
        }
        Ok(u64::from(self.table)
            | (u64::from(self.base.shared) << 4)
            | (u64::from(self.extra.shared) << 5)
            | (u64::from(self.entries) << 8)
            | (u64::from(self.collisions) << 20))
    }
    fn decode(src: &[u8], flags: u64) -> Self {
        Self {
            table: (flags & 7) as u8,
            base: Location {
                address: src.u64_at(0),
                shared: flags & 16 != 0,
            },
            extra: Location {
                address: src.u64_at(8),
                shared: flags & 32 != 0,
            },
            entries: ((flags >> 8) & 0xfff) as u16,
            collisions: ((flags >> 20) & 0x3ff) as u16,
        }
    }
}
/// IPv4 NAT initialization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Nat {
    /// Rule storage and dimensions.
    pub rules: Lookup,
    /// Base index table.
    pub index: Location,
    /// Collision index table.
    pub extra: Location,
    /// Public address configuration table offset.
    pub pdn: u32,
}

/// Table DMA target selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Bank {
    /// IPv4 NAT entries.
    Nat = 0,
    /// IPv4 NAT collisions.
    NatExtra = 1,
    /// IPv4 NAT index.
    Index = 2,
    /// IPv4 NAT index collisions.
    IndexExtra = 3,
    /// IPv6 connection records.
    Track = 4,
    /// IPv6 collision records.
    TrackExtra = 5,
}

impl Bank {
    /// Decode a table address selector.
    pub fn parse(value: u8) -> Result<Self> {
        Ok(match value {
            0 => Self::Nat,
            1 => Self::NatExtra,
            2 => Self::Index,
            3 => Self::IndexExtra,
            4 => Self::Track,
            5 => Self::TrackExtra,
            _ => return Err(Error::Range),
        })
    }
    /// Entry stride in bytes.
    pub const fn stride(self) -> u32 {
        match self {
            Self::Nat | Self::NatExtra => 32,
            Self::Index | Self::IndexExtra => 4,
            Self::Track | Self::TrackExtra => 64,
        }
    }
}
/// Two-byte table update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Update {
    /// Hardware table number.
    pub table: u8,
    /// Table segment.
    pub bank: Bank,
    /// Byte offset within the target.
    pub offset: u32,
    /// Replacement value.
    pub data: u16,
}

impl Update {
    /// Construct a half-word write within one entry, checking the table bounds.
    pub fn new(rules: Lookup, bank: Bank, index: u16, at: u8, data: u16) -> Result<Self> {
        rules.flags()?;
        let cap = if matches!(bank, Bank::NatExtra | Bank::IndexExtra | Bank::TrackExtra) {
            rules.collisions
        } else {
            rules.entries + 1
        };
        if index >= cap || u32::from(at) >= bank.stride() || at & 1 != 0 {
            return Err(Error::Range);
        }
        Ok(Self {
            table: rules.table,
            bank,
            offset: u32::from(index) * bank.stride() + u32::from(at),
            data,
        })
    }
}
/// Single 32-bit packet DMA task.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Task {
    /// System byte address.
    pub address: u32,
    /// Number of bytes.
    pub length: u16,
    /// Packet length.
    pub packet: u16,
    /// Complete task.
    pub complete: bool,
    /// End of frame.
    pub end: bool,
    /// Flush data.
    pub flush: bool,
    /// Lock pipe.
    pub lock: bool,
    /// Unlock pipe.
    pub unlock: bool,
}

/// Immediate commands supported by IPA v4.11.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Initialize hashable and linear table headers.
    Table(Init),
    /// Install local header table.
    LocalHeader(Region),
    /// Select system header table.
    SystemHeader(BusAddr),
    /// Masked register update.
    Register(Write),
    /// DMA between system and local memory.
    Memory(Dma),
    /// Select the destination pipe for a following data transfer.
    Packet(u8),
    /// Request a tag in the return status.
    Tag(u64),
    /// Initialize IPv4 NAT.
    Nat(Nat),
    /// Initialize IPv6 connection tracking.
    Track(Lookup),
    /// Atomic table half-word update.
    Update(Update),
    /// One-segment 32-bit DMA task.
    Task(Task),
}

/// Canonical zero-padded command payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Payload {
    opcode: u16,
    bytes: [u8; MAX],
    used: u8,
}
impl Payload {
    fn from_words(opcode: u16, words: &[u64]) -> Self {
        let mut bytes = [0; MAX];
        for (chunk, word) in bytes.as_chunks_mut::<8>().0.iter_mut().zip(words) {
            chunk.copy_from_slice(&word.to_le_bytes());
        }
        Self {
            opcode,
            bytes,
            used: (words.len() * 8) as u8,
        }
    }
    /// GSI immediate command opcode.
    pub const fn opcode(&self) -> u16 {
        self.opcode
    }
    /// Exactly the bytes read by the command sequencer.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.used)]
    }
}
/// Payload size by low opcode. Validate high pipeline controls with [`Command::decode`].
pub const fn size(opcode: u16) -> Option<usize> {
    match opcode as u8 {
        3 | 4 | 7 | 8 | 23 => Some(24),
        5 => Some(40),
        9 | 12 | 17 | 19 => Some(16),
        10 | 14 | 16 | 20 => Some(8),
        _ => None,
    }
}
impl Command {
    /// Pipeline barrier without updating a register.
    pub const fn barrier(pipeline: Pipeline) -> Self {
        Self::Register(Write {
            offset: 0,
            value: 0,
            mask: 0,
            pipeline,
        })
    }
    /// Encode and check all narrow fields. The caller also checks actual
    /// DMA mappings and the accessible SRAM and register extents.
    pub fn encode(self) -> Result<Payload> {
        let make = Payload::from_words;
        Ok(match self {
            Self::Table(init) => {
                let bits = init.hash.table()? | (init.plain.table()? << 28);
                if bits == 0 {
                    return Err(Error::Length);
                }
                make(
                    init.table.opcode(),
                    &[init.hash.system.0, bits, init.plain.system.0],
                )
            }
            Self::LocalHeader(r) => {
                if r.size == 0 {
                    return Err(Error::Length);
                }
                make(9, &[r.system.0, r.table()?])
            }
            Self::SystemHeader(addr) => make(10, &[addr.0]),
            Self::Register(w) => {
                if w.offset >= 1 << 20 {
                    return Err(Error::Range);
                }
                if w.offset & 3 != 0 {
                    return Err(Error::Alignment);
                }
                let first = (u64::from(w.offset >> 16) << 11)
                    | (u64::from(w.offset as u16) << 16)
                    | (u64::from(w.value) << 32);
                make(0x0c | w.pipeline.bits(), &[first, u64::from(w.mask)])
            }
            Self::Memory(d) => {
                let r = d.region;
                if !r.valid() {
                    return Err(Error::Address);
                }
                if d.clear && !d.read {
                    return Err(Error::Format);
                }
                let flags = (u64::from(d.clear) << 15)
                    | (u64::from(r.size) << 16)
                    | (u64::from(r.local) << 32)
                    | (u64::from(d.read) << 48);
                make(0x13 | d.pipeline.bits(), &[flags, r.system.0])
            }
            Self::Packet(id) => {
                if id >= 32 {
                    return Err(Error::Range);
                }
                make(16, &[u64::from(id)])
            }
            Self::Tag(tag) => {
                if tag > MAX_TAG {
                    return Err(Error::Range);
                }
                make(20, &[tag << 16])
            }
            Self::Nat(n) => {
                let flags = n.rules.flags()?
                    | (u64::from(n.index.shared) << 6)
                    | (u64::from(n.extra.shared) << 7)
                    | (u64::from(n.pdn) << 32);
                make(
                    5,
                    &[
                        n.rules.base.address,
                        n.rules.extra.address,
                        n.index.address,
                        n.extra.address,
                        flags,
                    ],
                )
            }
            Self::Track(t) => make(23, &[t.base.address, t.extra.address, t.flags()?]),
            Self::Update(u) => {
                if u.table >= 8 || u.offset & 1 != 0 {
                    return Err(Error::Range);
                }
                make(
                    14,
                    &[u64::from(u.table)
                        | (u64::from(u.bank as u8) << 4)
                        | (u64::from(u.offset) << 8)
                        | (u64::from(u.data) << 40)],
                )
            }
            Self::Task(t) => {
                if t.length == 0 || t.address.checked_add(u32::from(t.length) - 1).is_none() {
                    return Err(Error::Address);
                }
                let bits = u64::from(t.complete) << 11
                    | u64::from(t.end) << 12
                    | u64::from(t.flush) << 13
                    | u64::from(t.lock) << 14
                    | u64::from(t.unlock) << 15;
                make(
                    0x111,
                    &[
                        bits | (u64::from(t.length) << 16) | (u64::from(t.address) << 32),
                        u64::from(t.packet),
                    ],
                )
            }
        })
    }
    /// Strict decode for diagnostics and device models. Canonical re-encoding
    /// rejects reserved bits, unsupported controls and malformed lengths.
    pub fn decode(opcode: u16, src: &[u8]) -> Result<Self> {
        if src.len() != size(opcode).ok_or(Error::Opcode)? {
            return Err(Error::Length);
        }
        let first = src.u64_at(0);
        let cmd = match opcode as u8 {
            v @ (3 | 4 | 7 | 8) => {
                let ip = if v == 3 || v == 7 { Ip::V4 } else { Ip::V6 };
                let table = if v <= 4 {
                    Table::Filter(ip)
                } else {
                    Table::Route(ip)
                };
                let flags = src.u64_at(8);
                Self::Table(Init {
                    table,
                    hash: Region::from_bits(BusAddr(first), flags),
                    plain: Region::from_bits(BusAddr(src.u64_at(16)), flags >> 28),
                })
            }
            5 => {
                let flags = src.u64_at(32);
                Self::Nat(Nat {
                    rules: Lookup::decode(src, flags),
                    index: Location {
                        address: src.u64_at(16),
                        shared: flags & (1 << 6) != 0,
                    },
                    extra: Location {
                        address: src.u64_at(24),
                        shared: flags & (1 << 7) != 0,
                    },
                    pdn: src.u32_at(36),
                })
            }

            9 => Self::LocalHeader(Region::from_bits(BusAddr(first), src.u64_at(8))),
            10 => Self::SystemHeader(BusAddr(first)),
            12 => Self::Register(Write {
                offset: u32::from(src.u16_at(2)) | (u32::from(src.u16_at(0) >> 11) << 16),
                value: src.u32_at(4),
                mask: src.u32_at(8),
                pipeline: Pipeline::parse(opcode)?,
            }),
            14 => Self::Update(Update {
                table: src[0] & 7,
                bank: Bank::parse(src[0] >> 4)?,
                offset: src.u32_at(1),
                data: src.u16_at(5),
            }),
            16 => Self::Packet(src[0]),
            17 => Self::Task(Task {
                address: src.u32_at(4),
                length: src.u16_at(2),
                packet: src.u16_at(8),
                complete: first & (1 << 11) != 0,
                end: first & (1 << 12) != 0,
                flush: first & (1 << 13) != 0,
                lock: first & (1 << 14) != 0,
                unlock: first & (1 << 15) != 0,
            }),
            19 => Self::Memory(Dma {
                region: Region {
                    system: BusAddr(src.u64_at(8)),
                    local: src.u16_at(4),
                    size: src.u16_at(2),
                },
                read: src[6] != 0,
                clear: first & (1 << 15) != 0,
                pipeline: Pipeline::parse(opcode)?,
            }),
            20 => Self::Tag(first >> 16),
            23 => Self::Track(Lookup::decode(src, src.u64_at(16))),
            _ => return Err(Error::Opcode),
        };
        let p = cmd.encode()?;
        if p.opcode != opcode || p.bytes() != src {
            return Err(Error::Reserved);
        }
        Ok(cmd)
    }
}
