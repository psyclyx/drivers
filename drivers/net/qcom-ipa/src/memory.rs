//! Local SRAM geometry. All partition offsets are relative to
//! MEM_BADDR, all immediate command offsets include it.
//! linux: ipa_mem_config, ipa_mem_valid_one and ipa_table_mem_valid.
use crate::{Fault, Invalid, Result, regs::Flavor, regs::v5};
use hw::{Mmio, Reg};
use ipa::{Ip, Table};
/// Little-endian guard preceding a partition.
pub const CANARY: u32 = 0xdead_beef;
/// Classifier tables, in hardware initialization order.
pub const TABLES: [Table; 4] = [
    Table::Route(Ip::V4),
    Table::Route(Ip::V6),
    Table::Filter(Ip::V4),
    Table::Filter(Ip::V6),
];
/// SRAM partition names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    /// AP microcontroller interface.
    Control,
    /// Microcontroller information block.
    Info,
    /// Microcontroller event ring.
    Events,
    /// Normal rule pointers.
    Plain(Table),
    /// Hashable rule pointers.
    Hashed(Table),
    /// Modem header templates.
    ModemHeader,
    /// Application header templates.
    ApHeader,
    /// Modem processing contexts.
    ModemContexts,
    /// Application processing contexts.
    ApContexts,
    /// IPv4 translation entries.
    Nat,
    /// IPv6 connection tracking.
    Tracking,
    /// Packet data networks.
    Pdn,
    /// Modem quota counters.
    ModemQuota,
    /// Application quota counters.
    ApQuota,
    /// Tethering matrix.
    Tether,
    /// Drop counters.
    Drops,
    /// Filter and route counters.
    Counters,
    /// Modem scratch space.
    Modem,
    /// Additional reserved partition.
    Extra(u8),
    /// Final canary.
    End,
}

/// One SRAM allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Partition {
    /// Region purpose.
    pub area: Area,
    /// Byte offset relative to the start of usable SRAM.
    pub offset: u16,
    /// Payload bytes.
    pub size: u16,
    /// Guard words immediately before the payload.
    pub guards: u8,
}

impl Partition {
    /// Describe a partition at a fixed firmware ABI offset.
    pub const fn new(area: Area, offset: u16, size: u16, guards: u8) -> Self {
        Self {
            area,
            offset,
            size,
            guards,
        }
    }
    const fn begin(self) -> Option<u16> {
        self.offset.checked_sub((self.guards as u16) * 4)
    }
    const fn end(self) -> u32 {
        self.offset as u32 + self.size as u32
    }
    /// Resolve one nonempty byte range within this partition.
    pub const fn address(self, base: u16, at: u16, size: u16) -> Option<u16> {
        if size == 0 || at > self.size || size > self.size - at {
            return None;
        }
        let start = base as u32 + self.offset as u32 + at as u32;
        if start + size as u32 > 65536 {
            return None;
        }
        Some(start as u16)
    }
    fn valid(self) -> bool {
        if !self.offset.is_multiple_of(8) || self.begin().is_none() {
            return false;
        }
        if self.area == Area::End {
            return self.guards != 0 && self.size == 0;
        }
        if self.size == 0
            || !self
                .size
                .is_multiple_of(if self.area == Area::Modem { 4 } else { 8 })
        {
            return false;
        }
        match self.area {
            Area::Control => self.size >= 128,
            Area::Events => self.offset.is_multiple_of(1024),
            Area::ApContexts | Area::ModemContexts => self.size.is_multiple_of(32),
            Area::Pdn | Area::Counters => self.size.is_multiple_of(16),
            Area::ModemQuota | Area::ApQuota => self.size.is_multiple_of(24),
            Area::Plain(Table::Filter(_)) | Area::Hashed(Table::Filter(_)) => {
                (16..=264).contains(&self.size)
            }
            Area::Plain(Table::Route(_)) | Area::Hashed(Table::Route(_)) => {
                (16..=256).contains(&self.size)
            }
            _ => true,
        }
    }
}
/// Caller-supplied firmware memory contract.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout<'a> {
    /// Regions in any order.
    pub partitions: &'a [Partition],
    /// Mapped SRAM bytes including reservation.
    pub mapped: u32,
    /// Route IDs reserved at the start of both families.
    pub modem_routes: u8,
}

impl Layout<'_> {
    /// Locate an optional region.
    pub fn find(self, area: Area) -> Option<Partition> {
        self.partitions.iter().find(|p| p.area == area).copied()
    }
    /// Locate a required region.
    pub fn get(self, area: Area) -> Result<Partition> {
        self.find(area).ok_or(Invalid::Geometry.into())
    }
    /// Combined modem and optional AP header area.
    pub fn headers(self) -> Result<Partition> {
        let mut p = self.get(Area::ModemHeader)?;
        if let Some(ap) = self.find(Area::ApHeader) {
            if p.end() != u32::from(ap.offset) {
                return Err(Invalid::Header.into());
            }
            p.size = p.size.checked_add(ap.size).ok_or(Invalid::Geometry)?;
        }
        if p.size >= 4096 {
            return Err(Invalid::Header.into());
        }
        Ok(p)
    }
    /// Number of routing pointers for either family.
    pub fn routes(self) -> Result<u8> {
        Ok((self.get(Area::Plain(Table::Route(Ip::V4)))?.size / 8) as u8)
    }
    /// Check sizes, alignments, all canaries and table pairs before MMIO.
    pub fn validate(self, filtered: u32) -> Result<()> {
        if self.mapped < 8 || self.partitions.len() > 256 {
            return Err(Invalid::Geometry.into());
        }
        for (i, &p) in self.partitions.iter().enumerate() {
            if !p.valid() || p.end() > self.mapped || p.end() > 65536 {
                return Err(Invalid::Geometry.into());
            }
            for other in &self.partitions[..i] {
                if p.area == other.area
                    || u32::from(p.begin().ok_or(Invalid::Guard)?) < other.end()
                        && u32::from(other.begin().ok_or(Invalid::Guard)?) < p.end()
                {
                    return Err(Invalid::Guard.into());
                }
            }
        }
        self.get(Area::Control)?;
        self.headers()?;
        if self.get(Area::ModemContexts)?.end() != u32::from(self.get(Area::ApContexts)?.offset) {
            return Err(Invalid::Geometry.into());
        }
        for t in TABLES {
            let bytes = self.get(Area::Plain(t))?.size;
            let reference = match t {
                Table::Filter(_) => Table::Filter(Ip::V4),
                Table::Route(_) => Table::Route(Ip::V4),
            };
            if bytes != self.get(Area::Hashed(t))?.size
                || bytes != self.get(Area::Plain(reference))?.size
            {
                return Err(Invalid::Table.into());
            }
        }
        let slots = self.get(Area::Plain(Table::Filter(Ip::V4)))?.size / 8;
        if filtered.count_ones() >= u32::from(slots) || self.modem_routes >= self.routes()? {
            return Err(Invalid::Table.into());
        }
        Ok(())
    }
    pub(crate) fn coverage(self, d: Detected) -> Result<()> {
        for p in self.partitions {
            if p.end() > d.bytes {
                return Err(Invalid::Geometry.into());
            }
        }
        Ok(())
    }
    pub(crate) fn guards(self, sram: &impl Mmio, d: Detected, write: bool) -> Result<()> {
        for p in self.partitions {
            let first = usize::from(d.base) + usize::from(p.begin().ok_or(Invalid::Guard)?);
            for i in 0..usize::from(p.guards) {
                let guard = Reg::new(first + 4 * i);
                if write {
                    sram.write(guard, CANARY);
                }
                let v = sram.read(guard);
                if v != CANARY {
                    return Err(if v == u32::MAX {
                        crate::Error::Gone
                    } else {
                        Fault::Guard(guard.offset as u16).into()
                    });
                }
            }
        }
        Ok(())
    }
}
/// Read-only hardware capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Complete revision value.
    pub revision: u32,
    /// Endpoint mask toward IPA.
    pub tx: u32,
    /// Endpoint mask away from IPA.
    pub rx: u32,
    /// Endpoints 32 and up away from IPA, only on IPA 5.x.
    pub rx_high: u32,
    /// Reserved bytes at start of SRAM.
    pub base: u16,
    /// Accessible local memory after reservation.
    pub bytes: u32,
}

impl Detected {
    /// Decode FLAVOR_0 and SHARED_MEM_SIZE without assuming a fixed
    /// endpoint count. The 16-bit command address limits usable SRAM.
    pub const fn decode(revision: u32, flavor: u32, shared: u32, mapped: u32) -> Option<Self> {
        if revision == 0 || revision == u32::MAX {
            return None;
        }
        let f = Flavor(flavor);
        let tx = f.get(Flavor::TX);
        let rx = f.get(Flavor::RX);
        let start = f.get(Flavor::BASE);
        if start + rx > 32 {
            return None;
        }
        Self::resolve(revision, [tx, rx, start], shared, mapped)
    }
    /// [`Self::decode`] for the eight-bit counts of IPA 5.5.
    pub const fn decode_v5(revision: u32, flavor: u32, shared: u32, mapped: u32) -> Option<Self> {
        if revision == 0 || revision == u32::MAX {
            return None;
        }
        let f = v5::Flavor(flavor);
        let tx = f.get(v5::Flavor::TX);
        let rx = f.get(v5::Flavor::RX);
        let start = f.get(v5::Flavor::BASE);
        if start >= 32 || start + rx > v5::PIPES as u32 {
            return None;
        }
        Self::resolve(revision, [tx, rx, start], shared, mapped)
    }
    const fn resolve(revision: u32, pipes: [u32; 3], shared: u32, mapped: u32) -> Option<Self> {
        let [tx, rx, start] = pipes;
        if tx == 0 || rx == 0 || tx > start {
            return None;
        }
        let receive = ((1u64 << rx) - 1) << start;
        let base = (shared >> 16) * 8;
        let available = (shared & 0xffff) * 8;
        if base >= 65536 || base >= mapped || available == 0 {
            return None;
        }
        let limit = if mapped < 65536 { mapped } else { 65536 };
        let bytes = if available < limit - base {
            available
        } else {
            limit - base
        };
        Some(Self {
            revision,
            tx: (1 << tx) - 1,
            rx: receive as u32,
            rx_high: (receive >> 32) as u32,
            base: base as u16,
            bytes,
        })
    }
    /// Hardware permits use of this pipe in the given direction.
    pub const fn supports(self, id: u8, transmit: bool) -> bool {
        if id >= 32 {
            return id < 64 && !transmit && self.rx_high & (1 << (id - 32)) != 0;
        }
        (if transmit { self.tx } else { self.rx }) & (1 << id) != 0
    }
}
