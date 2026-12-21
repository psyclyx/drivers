//! Samsung packet processor DMA peer.
//!
//! Reads the AP's actual queue records. RX follows offered addresses or
//! produces its own ring descriptors. TX verifies slot addressing,
//! padding, end ownership and quota before advancing the peer cursor.
#![forbid(unsafe_code)]
use core::num::NonZeroU16;
use cpif::pktproc::{
    Address, CP_PADDING, End, FORE, MAX_RX, MAX_TX, Queue, REAR, RECORD, Rx, RxFormat, RxInfo, Tx,
    TxInfo,
};
use exynos_pktproc::{Config, Version};
use hw::{BusAddr, Segment};
use sim::{Ctx, Device, Presence, Width};

/// Peer view of the shared region. Queue bases and cursors themselves
/// are learned from DMA during [`Model::negotiate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Host-visible bus base.
    pub base: BusAddr,
    /// CP-visible base.
    pub modem: u64,
    /// Length of this mapping.
    pub bytes: u32,
    /// Width of queue bases.
    pub address: Address,
    /// Receive info offset, version and v1 payload limit.
    pub down: Option<(u32, Version, u16)>,
    /// Transmit info offset.
    pub up: Option<u32>,
    /// Fixed uplink strides in queue order.
    pub slots: [u16; 2],
    /// CP padding required on uplink.
    pub padding: bool,
    /// Burst termination policy announced by the peer.
    pub end: End,
}
impl ModelConfig {
    /// Populate out-of-band mapping facts from the same integration
    /// data used by the host. The AP must still publish its layout.
    pub fn for_window(config: Config, base: BusAddr) -> exynos_pktproc::Result<Self> {
        let bytes = config.layout()?.bytes();
        Ok(Self {
            base,
            modem: config.base,
            bytes,
            address: config.address,
            down: config
                .rx
                .map(|r| (r.regions.info.offset, r.version, r.max_packet)),
            up: config.tx.map(|t| t.regions.info.offset),
            slots: config.tx.map_or([0; 2], |t| [t.stride(0), t.stride(1)]),
            padding: config.tx.is_some_and(|t| t.padding),
            end: End::Host(NonZeroU16::new(4).unwrap()),
        })
    }
}
/// One-shot peer fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Corrupt the next transmitted RX descriptor's address.
    Address(u64),
    /// Corrupt the next payload size.
    Length(u16),
    /// Corrupt the next channel.
    Channel(u8),
    /// Set a reserved address bit on a socket descriptor.
    Reserved,
    /// Supply no usable uplink quota.
    Quota,
}
/// Model contract error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Peer removed.
    Gone,
    /// Missing mapping or queue.
    Layout,
    /// Invalid AP publication.
    Descriptor,
    /// No available receive space.
    Full,
}
/// Captured AP packet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Packet {
    /// Uplink queue.
    pub queue: u8,
    /// Descriptor as seen at the peer.
    pub descriptor: Tx,
    /// Payload excluding any CP trailer.
    pub data: Vec<u8>,
}
#[derive(Debug, Clone, Copy)]
struct Ring {
    info: BusAddr,
    descriptors: BusAddr,
    count: u32,
    slots: u64,
    current: u32,
}
impl Ring {
    fn next(self) -> u32 {
        if self.current + 1 == self.count {
            0
        } else {
            self.current + 1
        }
    }
    fn descriptor(self, stride: usize) -> BusAddr {
        self.descriptors
            .offset(u64::from(self.current) * stride as u64)
    }
}
/// Emulated modem-side packet processor.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    rx: Vec<Ring>,
    tx: Vec<Ring>,
    format: RxFormat,
    limit: u16,
    exclusive: bool,
    fault: Option<Fault>,
    interrupts: u8,
    /// Captures in consumption order.
    pub packets: Vec<Packet>,
}
impl Model {
    /// Before the first IPC generation.
    #[must_use]
    pub const fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0),
            rx: Vec::new(),
            tx: Vec::new(),
            format: RxFormat::Ring,
            limit: 0,
            exclusive: false,
            fault: None,
            interrupts: 0,
            packets: Vec::new(),
        }
    }
    /// Fixed mapping.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Corrupt a completion or negotiation.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// The modem stops DMA and interrupts. Already shared RAM retains
    /// its contents. The CPIF owner signals link loss out of band.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.interrupts = 0;
    }
    fn alive(&self) -> Result<(), Error> {
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(Error::Gone)
        }
    }
    fn range(&self, offset: u64, len: u64) -> Result<BusAddr, Error> {
        if offset
            .checked_add(len)
            .is_none_or(|end| end > u64::from(self.cfg.bytes))
            || self
                .cfg
                .base
                .0
                .checked_add(u64::from(self.cfg.bytes))
                .is_none()
        {
            return Err(Error::Layout);
        }
        Ok(self.cfg.base.offset(offset))
    }
    fn translate(&self, address: u64, len: u64) -> Result<BusAddr, Error> {
        self.range(
            address.checked_sub(self.cfg.modem).ok_or(Error::Layout)?,
            len,
        )
    }
    fn ring(&self, cx: &Ctx, offset: u64, stride: usize, preposted: bool) -> Result<Ring, Error> {
        let info = self.range(offset, RECORD as u64)?;
        let mut bytes = [0; RECORD];
        cx.read(info, &mut bytes);
        let q = Queue::parse(self.cfg.address, &bytes).map_err(|_| Error::Layout)?;
        if (q.fore != 0 && !preposted) || q.rear != 0 {
            return Err(Error::Layout);
        }
        let descriptors = self.translate(q.descriptors, u64::from(q.count) * stride as u64)?;
        self.translate(q.buffers, 1)?;
        Ok(Ring {
            info,
            descriptors,
            count: q.count,
            slots: q.buffers,
            current: 0,
        })
    }
    /// Read shared parameters after AP preparation, reply with quota and
    /// end ownership. The controller can start afterwards.
    pub fn negotiate(&mut self, cx: &mut Ctx) -> Result<(), Error> {
        self.alive()?;
        self.rx.clear();
        self.tx.clear();
        self.interrupts = 0;
        if let Some((off, version, limit)) = self.cfg.down {
            let mut record = u64::from(off);
            let count = if version == Version::V2 {
                let info = RxInfo(cx.read_u32_le(self.range(record, 4)?));
                self.format = match info.get(RxInfo::MODE) {
                    0 => RxFormat::Ring,
                    1 => RxFormat::Socket,
                    _ => return Err(Error::Layout),
                };
                self.limit = info.get(RxInfo::SIZE) as u16;
                self.exclusive = info.get(RxInfo::IRQ) != 0;
                record += 4;
                info.get(RxInfo::QUEUES) as u8
            } else {
                self.format = RxFormat::Ring;
                self.limit = limit;
                self.exclusive = false;
                1
            };
            if !(1..=MAX_RX).contains(&count) || self.limit == 0 {
                return Err(Error::Layout);
            }
            for _ in 0..count {
                self.rx.push(self.ring(
                    cx,
                    record,
                    self.format.stride(),
                    self.format == RxFormat::Socket,
                )?);
                record += RECORD as u64;
            }
        }
        if let Some(off) = self.cfg.up {
            let addr = self.range(u64::from(off), 8)?;
            let info = TxInfo(cx.read_u32_le(addr));
            let count = info.get(TxInfo::QUEUES) as u8;
            if !(1..=MAX_TX).contains(&count) {
                return Err(Error::Layout);
            }
            let mut record = u64::from(off) + 8;
            for _ in 0..count {
                self.tx.push(self.ring(cx, record, Tx::STRIDE, false)?);
                record += RECORD as u64;
            }
            let (owner, quota) = if self.fault == Some(Fault::Quota) {
                self.fault = None;
                (0, 0)
            } else {
                match self.cfg.end {
                    End::Host(n) => (0, u32::from(n.get())),
                    End::Peer => (1, 0),
                }
            };
            cx.write_u32_le(addr.offset(4), quota);
            cx.write_u32_le(addr, info.with(TxInfo::CP_END, owner).0);
        }
        Ok(())
    }
    /// Write one packet and publish a completion. The caller supplies
    /// metadata. The peer derives address, length and queue control.
    pub fn deliver(&mut self, cx: &mut Ctx, index: u8, d: Rx, body: &[u8]) -> Result<(), Error> {
        self.deliver_mapped(cx, index, d, body, |segment| Some(segment.addr))
    }
    /// Deliver through the caller's IOMMU translation of the data slot.
    /// Control and descriptors remain in the fixed mapped prefix.
    pub fn deliver_mapped(
        &mut self,
        cx: &mut Ctx,
        index: u8,
        mut d: Rx,
        body: &[u8],
        translate: impl FnOnce(Segment) -> Option<BusAddr>,
    ) -> Result<(), Error> {
        self.alive()?;
        if body.is_empty() || body.len() > usize::from(self.limit) {
            return Err(Error::Descriptor);
        }
        let mut q = *self.rx.get(usize::from(index)).ok_or(Error::Layout)?;
        let address = q.descriptor(self.format.stride());
        let publish = match self.format {
            RxFormat::Ring => {
                let rear = cx.read_u32_le(q.info.offset(REAR as u64));
                if rear >= q.count {
                    return Err(Error::Descriptor);
                }
                if q.next() == rear {
                    return Err(Error::Full);
                }
                d.address = q.slots + u64::from(q.current) * u64::from(self.limit);
                FORE
            }
            RxFormat::Socket => {
                let fore = cx.read_u32_le(q.info.offset(FORE as u64));
                if fore >= q.count {
                    return Err(Error::Descriptor);
                }
                if fore == q.current {
                    return Err(Error::Full);
                }
                let mut offered = [0; 16];
                cx.read(address, &mut offered);
                let slot = Rx::parse(self.format, &offered).map_err(|_| Error::Descriptor)?;
                let expected = if q.current == 0 {
                    128
                } else if q.current + 1 == q.count {
                    8
                } else {
                    0
                };
                if slot.control != expected || slot.address < q.slots || slot.length != 0 {
                    return Err(Error::Descriptor);
                }
                d.address = slot.address;
                d.control = slot.control;
                REAR
            }
        };
        d.length = body.len() as u16;
        let iova = self.translate(d.address, body.len() as u64)?;
        let backing = translate(Segment::new(iova, body.len() as u32)).ok_or(Error::Layout)?;
        cx.write(backing, body);
        let fault = self.fault.take();
        match fault {
            Some(Fault::Address(addr)) => d.address = addr,
            Some(Fault::Length(n)) => d.length = n,
            Some(Fault::Channel(channel)) => d.channel = channel,
            _ => (),
        }
        let mut bytes = [0; 24];
        let n = d
            .write(self.format, &mut bytes)
            .map_err(|_| Error::Descriptor)?;
        if fault == Some(Fault::Reserved) {
            bytes[4] |= 16;
        }
        cx.write(address, &bytes[..n]);
        q.current = q.next();
        self.rx[usize::from(index)] = q;
        cx.write_u32_le(q.info.offset(publish as u64), q.current);
        self.interrupts |= 1 << if self.exclusive { index } else { 0 };
        Ok(())
    }
    /// Consume all visible uplink entries on one queue.
    pub fn collect(&mut self, cx: &mut Ctx, index: u8) -> Result<u32, Error> {
        self.alive()?;
        let mut q = *self.tx.get(usize::from(index)).ok_or(Error::Layout)?;
        let fore = cx.read_u32_le(q.info.offset(FORE as u64));
        if fore >= q.count {
            return Err(Error::Descriptor);
        }
        let slot = u64::from(self.cfg.slots[usize::from(index)]);
        let extra = if self.cfg.padding { CP_PADDING } else { 0 };
        let mut n = 0;
        let mut since = 0;
        while q.current != fore {
            let mut bytes = [0; Tx::STRIDE];
            cx.read(q.descriptor(Tx::STRIDE), &mut bytes);
            let d = Tx::parse(&bytes).map_err(|_| Error::Descriptor)?;
            if d.length != d.total
                || d.length <= extra
                || u64::from(d.length) > slot
                || d.address != q.slots + slot * u64::from(q.current)
                || d.control.0 & 3 != 0
            {
                return Err(Error::Descriptor);
            }
            since += 1;
            match self.cfg.end {
                End::Peer if d.last => return Err(Error::Descriptor),
                End::Host(limit)
                    if (since == u32::from(limit.get()) || q.next() == fore) && !d.last =>
                {
                    return Err(Error::Descriptor);
                }
                _ => (),
            }
            if d.last {
                since = 0;
            }
            let mut data = vec![0; d.length as usize];
            cx.read(self.translate(d.address, u64::from(d.length))?, &mut data);
            let len = (d.length - extra) as usize;
            if data[len..].iter().any(|v| *v != 0) {
                return Err(Error::Descriptor);
            }
            data.truncate(len);
            self.packets.push(Packet {
                queue: index,
                descriptor: d,
                data,
            });
            q.current = q.next();
            self.tx[usize::from(index)] = q;
            cx.write_u32_le(q.info.offset(REAR as u64), q.current);
            n += 1;
        }
        Ok(n)
    }
    /// Clear one queue source or the shared source.
    pub fn ack(&mut self, index: u8) {
        if index < MAX_RX {
            self.interrupts &= !(1 << index);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, width: Width) -> u64 {
        width.mask()
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
    fn irq_asserted(&self) -> bool {
        self.interrupts != 0
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        (0..u16::from(MAX_RX))
            .filter(|i| self.interrupts & (1 << i) != 0)
            .collect()
    }
}
