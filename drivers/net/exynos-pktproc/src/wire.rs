//! Window and cursor calculations without DMA or I/O.
//!
//! linux: pktproc_create, pktproc_adjust_size and pktproc_create_ul.
use crate::{Invalid, Result};
use cpif::{
    Kind, Protocol,
    pktproc::{Address, CP_PADDING, HIGH_PRIORITY, MAX_RX, MAX_TX, Queue, RECORD, RxFormat, Tx},
};

/// Offsets are relative to the start of the shared packet area.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Byte offset.
    pub offset: u32,
    /// Available bytes.
    pub len: u32,
}
impl Region {
    /// Region without checking the enclosing area.
    pub const fn new(offset: u32, len: u32) -> Self {
        Self { offset, len }
    }
    fn end(self) -> Result<u32> {
        if self.len == 0 || !self.offset.is_multiple_of(4) {
            return Err(Invalid::Layout.into());
        }
        self.offset
            .checked_add(self.len)
            .ok_or_else(|| Invalid::Layout.into())
    }
}
/// Three disjoint regions for one direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Regions {
    /// Shared parameter and queue words.
    pub info: Region,
    /// Packed descriptor arrays, one per queue.
    pub descriptors: Region,
    /// Per-queue data slots.
    pub buffers: Region,
}
impl Regions {
    const fn all(self) -> [Option<Region>; 3] {
        [Some(self.info), Some(self.descriptors), Some(self.buffers)]
    }
}
/// Downlink information format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Version {
    /// Single ring without a parameter word.
    V1,
    /// Up to four ring or socket queues.
    V2,
}
/// Receive queue settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Downlink {
    /// Three regions in the shared window.
    pub regions: Regions,
    /// Information version.
    pub version: Version,
    /// Ring or posted slots.
    pub format: RxFormat,
    /// Number of queues.
    pub queues: u8,
    /// One MSI per queue.
    pub exclusive: bool,
    /// Payload size limit advertised to the modem.
    pub max_packet: u16,
    /// Physical slot stride, including any front and back padding.
    pub slot: u32,
    /// Bytes reserved before each posted socket buffer.
    pub front: u16,
    /// Unposted slots including the mandatory empty position.
    pub reserve: u32,
}
impl Downlink {
    /// V2 socket queues with tightly packed slots.
    pub const fn sockets(regions: Regions, queues: u8, max_packet: u16) -> Self {
        Self {
            regions,
            version: Version::V2,
            format: RxFormat::Socket,
            queues,
            exclusive: false,
            max_packet,
            slot: max_packet as u32,
            front: 0,
            reserve: 1,
        }
    }
    /// Size a V2 socket downlink for [`crate::pages::Paged`].
    ///
    /// `granule` is the domain's minimum page size. `front` and `tail`
    /// are bytes reserved by the host stack, including its alignment
    /// padding. Set `fragment` to the page fragment cache size in bytes
    /// for a refill margin, or zero for the single empty slot only.
    /// This replaces `slot`, `reserve` and `front`, and shortens the
    /// buffer area to equal whole posting units per queue. Check the
    /// complete layout with [`Config::layout`] and [`crate::pages::Storage::new`].
    ///
    /// linux: link_rx_pktproc.c pktproc_adjust_size and pktproc_create.
    pub fn for_pages(mut self, granule: u64, front: u16, tail: u16, fragment: u32) -> Result<Self> {
        let granule = u32::try_from(granule).map_err(|_| Invalid::Page)?;
        if !granule.is_power_of_two()
            || !(1..=MAX_RX).contains(&self.queues)
            || self.max_packet == 0
            || self.format != RxFormat::Socket
            || self.version != Version::V2
        {
            return Err(Invalid::Page.into());
        }
        let buffers = &mut self.regions.buffers;
        buffers.end()?;
        if !buffers.offset.is_multiple_of(granule) {
            return Err(Invalid::Page.into());
        }
        let needed = u32::from(front) + u32::from(self.max_packet) + u32::from(tail);
        let slot = needed.next_power_of_two();
        let unit = granule.max(slot);
        let queues = u32::from(self.queues);
        let capacity = buffers.len / queues / unit * unit;
        let reserve = (fragment / slot).checked_add(1).ok_or(Invalid::Page)?;
        if capacity / slot < reserve || capacity / slot - reserve < unit / slot {
            return Err(Invalid::Page.into());
        }
        buffers.len = capacity * queues;
        self.slot = slot;
        self.front = front;
        self.reserve = reserve;
        Ok(self)
    }
}
/// Transmit queue settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Uplink {
    /// Three regions in the shared window.
    pub regions: Regions,
    /// One or two queues.
    pub queues: u8,
    /// Normal queue slot stride.
    pub max_packet: u16,
    /// Reserve the negotiated CP trailer in the descriptor length.
    pub padding: bool,
    /// Dedicate queue zero to pure TCP ACKs.
    pub ack_only: bool,
}
impl Uplink {
    /// Slot stride for one available queue.
    pub const fn stride(self, index: u8) -> u16 {
        if self.ack_only && index == 0 {
            HIGH_PRIORITY
        } else {
            self.max_packet
        }
    }
    /// Extra bytes reported to the peer.
    pub const fn extra(self) -> u32 {
        if self.padding { CP_PADDING } else { 0 }
    }
}
/// Parameters supplied by the shared-memory owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// CP-visible base of byte zero.
    pub base: u64,
    /// Width and granularity of queue bases.
    pub address: Address,
    /// Channel numbering.
    pub protocol: Protocol,
    /// Extended PDP numbering.
    pub extended: bool,
    /// Optional downlink.
    pub rx: Option<Downlink>,
    /// Optional uplink.
    pub tx: Option<Uplink>,
}
impl Config {
    /// Check that a channel belongs to the raw IP range.
    pub const fn accepts(self, channel: u8) -> bool {
        matches!(
            self.protocol.classify(channel, self.extended),
            Some(Kind::Packet)
        )
    }
    /// Validate all active regions and calculate queues before publication.
    pub fn layout(self) -> Result<Layout> {
        let mut layout = Layout {
            bytes: self.size()?,
            rx: [None; MAX_RX as usize],
            tx: [None; MAX_TX as usize],
        };
        if let Some(rx) = self.rx {
            if rx.queues == 0
                || rx.queues > MAX_RX
                || rx.reserve == 0
                || rx.max_packet == 0
                || rx.slot < u32::from(rx.front) + u32::from(rx.max_packet)
                || (rx.format == RxFormat::Ring && (rx.front != 0 || rx.reserve != 1))
                || (rx.version == Version::V1
                    && (rx.format != RxFormat::Ring || rx.queues != 1 || rx.exclusive))
            {
                return Err(Invalid::Layout.into());
            }
            let prefix = if rx.version == Version::V1 { 0 } else { 4 };
            let mut map = Builder::new(self, rx.regions, rx.queues, prefix)?;
            for index in 0..rx.queues {
                let q = map.queue(index, rx.slot, rx.max_packet, rx.format.stride() as u32)?;
                if q.count <= rx.reserve
                    || (rx.format == RxFormat::Ring
                        && self.base + u64::from(q.buffers) + u64::from(q.capacity) > 1 << 32)
                {
                    return Err(Invalid::Layout.into());
                }
                layout.rx[usize::from(index)] = Some(q);
            }
        }
        if let Some(tx) = self.tx {
            if tx.queues == 0
                || tx.queues > MAX_TX
                || u32::from(tx.max_packet) <= tx.extra()
                || (tx.ack_only && tx.queues != 2)
            {
                return Err(Invalid::Layout.into());
            }
            let mut map = Builder::new(self, tx.regions, tx.queues, 8)?;
            for index in 0..tx.queues {
                let slot = u32::from(tx.stride(index));
                let q = map.queue(index, slot, (slot - tx.extra()) as u16, Tx::STRIDE as u32)?;
                layout.tx[usize::from(index)] = Some(q);
            }
        }
        Ok(layout)
    }
    /// Rebase the uplink to the first transmit region. Returns its
    /// offset in the original shared area and the standalone config.
    /// Use this when the downlink data region is separately paged.
    pub fn uplink_window(self) -> Result<(u32, Self)> {
        self.layout()?;
        let mut tx = self.tx.ok_or(Invalid::Layout)?;
        let r = &mut tx.regions;
        let start = r
            .info
            .offset
            .min(r.descriptors.offset)
            .min(r.buffers.offset);
        r.info.offset -= start;
        r.descriptors.offset -= start;
        r.buffers.offset -= start;
        Ok((
            start,
            Self {
                base: self.base + u64::from(start),
                rx: None,
                tx: Some(tx),
                ..self
            },
        ))
    }
    fn size(self) -> Result<u32> {
        let [rx_info, rx_desc, rx_data] = self.rx.map_or([None; 3], |r| r.regions.all());
        let [tx_info, tx_desc, tx_data] = self.tx.map_or([None; 3], |t| t.regions.all());
        let regions = [rx_info, rx_desc, rx_data, tx_info, tx_desc, tx_data];
        let mut size = 0;
        for (i, region) in regions.iter().enumerate() {
            let Some(r) = region else { continue };
            let end = r.end()?;
            for other in regions[..i].iter().flatten() {
                if r.offset < other.end()? && other.offset < end {
                    return Err(Invalid::Layout.into());
                }
            }
            size = size.max(end);
        }
        let limit = match self.address {
            Address::Bits32 => 1 << 32,
            Address::Bits36 => 1 << 36,
        };
        if size == 0
            || !self.base.is_multiple_of(4)
            || self
                .base
                .checked_add(u64::from(size))
                .is_none_or(|end| end > limit)
        {
            return Err(Invalid::Layout.into());
        }
        Ok(size)
    }
}

/// Fixed queue offsets. Every offset is relative to the shared window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Queue record.
    pub info: u32,
    /// Array of descriptors.
    pub descriptors: u32,
    /// Payload slots.
    pub buffers: u32,
    /// Space for payload slots including any alignment remainder.
    pub capacity: u32,
    /// Number of entries including reserved space.
    pub count: u32,
    /// Payload slot stride.
    pub slot: u32,
    /// Payload limit excluding padding.
    pub limit: u16,
    /// Descriptor stride.
    pub stride: u32,
}
impl Geometry {
    pub(crate) const fn descriptor(self, index: u32) -> usize {
        (self.descriptors + self.stride * index) as usize
    }
    pub(crate) const fn buffer(self, index: u32) -> usize {
        (self.buffers + self.slot * index) as usize
    }
    pub(crate) const fn record(self, base: u64) -> Queue {
        Queue {
            descriptors: base + self.descriptors as u64,
            count: self.count,
            buffers: base + self.buffers as u64,
            fore: 0,
            rear: 0,
        }
    }
}
/// All validated queue geometries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    bytes: u32,
    rx: [Option<Geometry>; MAX_RX as usize],
    tx: [Option<Geometry>; MAX_TX as usize],
}
impl Layout {
    /// Required mapping size.
    pub const fn bytes(&self) -> u32 {
        self.bytes
    }
    /// Downlink queue geometry.
    pub fn rx(&self, index: u8) -> Option<Geometry> {
        self.rx.get(usize::from(index)).copied().flatten()
    }
    /// Uplink queue geometry.
    pub fn tx(&self, index: u8) -> Option<Geometry> {
        self.tx.get(usize::from(index)).copied().flatten()
    }
    pub(crate) fn queues(&self) -> impl Iterator<Item = Geometry> + '_ {
        self.rx.iter().chain(&self.tx).flatten().copied()
    }
}
struct Builder {
    cfg: Config,
    info: u32,
    desc: u32,
    end: u32,
    buffers: u32,
    capacity: u32,
}
impl Builder {
    fn new(cfg: Config, regions: Regions, queues: u8, prefix: u32) -> Result<Self> {
        if regions.info.len < prefix + u32::from(queues) * RECORD as u32 {
            return Err(Invalid::Layout.into());
        }
        Ok(Self {
            cfg,
            info: regions.info.offset + prefix,
            desc: regions.descriptors.offset,
            end: regions.descriptors.end()?,
            buffers: regions.buffers.offset,
            capacity: regions.buffers.len / u32::from(queues),
        })
    }
    fn queue(&mut self, index: u8, slot: u32, limit: u16, stride: u32) -> Result<Geometry> {
        let count = self.capacity / slot;
        if count < 2 || count > (self.end - self.desc) / stride {
            return Err(Invalid::Layout.into());
        }
        let geometry = Geometry {
            info: self.info + u32::from(index) * RECORD as u32,
            descriptors: self.desc,
            buffers: self.buffers + u32::from(index) * self.capacity,
            capacity: self.capacity,
            count,
            slot,
            limit,
            stride,
        };
        self.desc += count * stride;
        geometry
            .record(self.cfg.base)
            .encode(self.cfg.address)
            .map_err(|_| Invalid::Layout)?;
        Ok(geometry)
    }
}

/// Advance a valid cursor by at most one ring length, without integer overflow.
pub(crate) const fn advance(index: u32, step: u32, count: u32) -> u32 {
    if step >= count - index {
        step - (count - index)
    } else {
        index + step
    }
}
/// Occupied distance in the forward direction.
pub(crate) const fn distance(from: u32, to: u32, count: u32) -> u32 {
    if to < from {
        count - from + to
    } else {
        to - from
    }
}
