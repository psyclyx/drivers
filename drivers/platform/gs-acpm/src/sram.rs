//! Bounds-checked firmware descriptors. All offsets are bytes from SRAM base.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    regs::{
        ADDRESS, AP_POLL, BUFFERS, BUILD_INFO, BUILD_VERSION_LAST, FVMAP, ID, IPC_AP_MAX,
        IPC_CHANNELS, NAME, NEXT, NUM_IPC_CHANNELS, NUM_PLUGINS, PLUGIN_OPS, PLUGINS, Q_ELEM_SIZE,
        Q_LEN, RX_BASE, RX_FRONT, RX_REAR, SIZE, TX_BASE, TX_FRONT, TX_REAR, TYPE,
    },
};
use hw::{Mmio, Reg, Window};
const BAD: Error = Error::Device(Fault::Region);
const DIRECTORY: Error = Error::Device(Fault::Directory);
/// Descriptor size in bytes.
pub const DESCRIPTOR: u32 = 72;
/// Plugin record size.
pub const PLUGIN_SIZE: u32 = 48;
/// Mapped SRAM region checked against the aperture at discovery.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    start: u32,
    bytes: u32,
}
impl Region {
    /// Byte offset from SRAM base.
    #[must_use]
    pub const fn start(self) -> u32 {
        self.start
    }
    /// Number of valid bytes.
    #[must_use]
    pub const fn bytes(self) -> u32 {
        self.bytes
    }
    pub(crate) const fn check(start: u32, bytes: u32, limit: u32) -> Result<Self> {
        if start & 3 != 0 || bytes == 0 || start > limit || bytes > limit - start {
            return Err(BAD);
        }
        Ok(Self { start, bytes })
    }
    pub(crate) const fn overlaps(self, other: Self) -> bool {
        self.start < other.start + other.bytes && other.start < self.start + self.bytes
    }
    pub(crate) fn index(self, delta: u32, bytes: u32) -> Result<usize> {
        if delta & 3 != 0 || delta > self.bytes || bytes > self.bytes - delta {
            return Err(BAD);
        }
        Ok((self.start + delta) as usize)
    }
    fn map<M: Mmio>(self, s: &M) -> Window<&M> {
        Window::new(s, self.start as usize)
    }
}
/// Read a pointer or a size. Payload words use plain MMIO instead.
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        n => Ok(n),
    }
}
fn array(start: u32, count: u32, stride: u32, limit: u32) -> Result<Region> {
    Region::check(start, count.checked_mul(stride).ok_or(BAD)?, limit)
}
/// Producer and consumer indices point to separate 32-bit words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ring {
    /// Producer cursor.
    pub front: Region,
    /// Consumer cursor.
    pub rear: Region,
    /// Elements.
    pub data: Region,
}

impl Ring {
    fn load(m: &impl Mmio, tx: bool, entries: u32, stride: u32, limit: u32) -> Result<Self> {
        // Descriptors describe the firmware's end of the link.
        let (front, rear, base) = if tx {
            (RX_FRONT, RX_REAR, RX_BASE)
        } else {
            (TX_FRONT, TX_REAR, TX_BASE)
        };
        Ok(Self {
            front: Region::check(read(m, front)?, 4, limit)?,
            rear: Region::check(read(m, rear)?, 4, limit)?,
            data: array(read(m, base)?, entries, stride, limit)?,
        })
    }
    pub(crate) fn regions(self) -> [Region; 3] {
        [self.front, self.rear, self.data]
    }
    pub(crate) fn cursor(m: &impl Mmio, region: Region, entries: u32) -> Result<u32> {
        let n = read(m, Reg::new(region.start as usize))?;
        if n >= entries {
            return Err(Error::Device(Fault::Cursor(n)));
        }
        Ok(n)
    }
    pub(crate) fn at(self, idx: u32, size: u32) -> Result<usize> {
        self.data.index(idx.checked_mul(size).ok_or(BAD)?, size)
    }
}
/// Delivery mechanism.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Two circular queues.
    Queue,
    /// Firmware replaces the current sample.
    Buffer,
}

/// One discovered endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Doorbell bit.
    pub id: u8,
    /// Transport.
    pub kind: Kind,
    /// Default delivery mode.
    pub polling: bool,
    /// Entries per ring.
    pub entries: u32,
    /// Bytes per command.
    pub size: u32,
    /// Host transmit queue.
    pub outgoing: Option<Ring>,
    /// Host receive queue.
    pub incoming: Option<Ring>,
    /// Latest-value buffer.
    pub buffer: Option<Region>,
    /// AP-written half of a bidirectional buffer channel.
    pub requests: Option<Region>,
}

impl Info {
    pub(crate) fn load(s: &impl Mmio, desc: Region, limit: u32) -> Result<Self> {
        let m = &desc.map(s);
        let id = read(m, ID)?;
        let size = read(m, Q_ELEM_SIZE)?;
        if id >= 16 || size == 0 || size & 3 != 0 {
            return Err(DIRECTORY);
        }
        let polling = read(m, AP_POLL)? != 0;
        let kind = match read(m, TYPE)? {
            1 => Kind::Queue,
            2 => Kind::Buffer,
            n => return Err(Error::Unsupported(Unsupported::Type(n))),
        };
        let mut info = Self {
            id: id as u8,
            kind,
            polling,
            entries: 1,
            size,
            outgoing: None,
            incoming: None,
            buffer: None,
            requests: None,
        };
        if kind == Kind::Buffer {
            // Latest-value receivers read one element, while a paired
            // state table spans q_len elements in each direction.
            let entries = read(m, Q_LEN)?.max(1);
            info.entries = entries;
            info.buffer = Some(array(read(m, TX_BASE)?, entries, size, limit)?);
            let requests = read(m, RX_BASE)?;
            if requests != 0 {
                info.requests = Some(array(requests, entries, size, limit)?);
            }
        } else {
            let entries = read(m, Q_LEN)?;
            if entries < 2 {
                return Err(DIRECTORY);
            }
            info.entries = entries;
            info.incoming = Some(Ring::load(m, false, entries, size, limit)?);
            info.outgoing = Some(Ring::load(m, true, entries, size, limit)?);
        }
        Ok(info)
    }
    pub(crate) fn regions(self) -> impl Iterator<Item = Region> {
        self.incoming
            .into_iter()
            .chain(self.outgoing)
            .flat_map(Ring::regions)
            .chain(self.buffer)
            .chain(self.requests)
    }
    /// Doorbell mask.
    #[must_use]
    pub const fn mask(self) -> u16 {
        1 << self.id
    }
}
/// Firmware metadata validated at discovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Directory {
    pub(crate) header: Region,
    pub(crate) channels: Region,
    plugins: Option<Region>,
    limit: u32,
}
impl Directory {
    pub(crate) fn load(s: &impl Mmio, header: Region, limit: u32) -> Result<Self> {
        let m = &header.map(s);
        let count = read(m, IPC_AP_MAX)?;
        if count == 0 || count > 16 || count > read(m, NUM_IPC_CHANNELS)? {
            return Err(DIRECTORY);
        }
        let channels = array(read(m, IPC_CHANNELS)?, count, DESCRIPTOR, limit)?;
        let n = read(m, NUM_PLUGINS)?;
        let plugins = if n > 0 {
            Some(array(read(m, PLUGINS)?, n, PLUGIN_SIZE, limit)?)
        } else {
            None
        };
        if channels.overlaps(header)
            || plugins.is_some_and(|p| p.overlaps(header) || p.overlaps(channels))
        {
            return Err(DIRECTORY);
        }
        Ok(Self {
            header,
            channels,
            plugins,
            limit,
        })
    }
    /// AP-visible channels in descriptor order.
    #[must_use]
    pub const fn len(self) -> usize {
        (self.channels.bytes / DESCRIPTOR) as usize
    }
    /// At least one channel must be present for successful discovery.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.channels.bytes == 0
    }
    pub(crate) fn info(self, s: &impl Mmio, i: usize) -> Result<Info> {
        if i >= self.len() {
            return Err(DIRECTORY);
        }
        let desc = Region::check(
            self.channels.start + i as u32 * DESCRIPTOR,
            DESCRIPTOR,
            self.limit,
        )?;
        let info = Info::load(s, desc, self.limit)?;
        for (index, r) in info.regions().enumerate() {
            if self.overlaps(r) || info.regions().take(index).any(|p| r.overlaps(p)) {
                return Err(DIRECTORY);
            }
        }
        Ok(info)
    }
    pub(crate) fn overlaps(self, r: Region) -> bool {
        r.overlaps(self.header)
            || r.overlaps(self.channels)
            || self.plugins.is_some_and(|p| p.overlaps(r))
    }

    pub(crate) fn fvmap(self, s: &impl Mmio, bytes: u32) -> Result<Option<Region>> {
        let offset = read(&self.header.map(s), FVMAP)?;
        if offset == 0 {
            Ok(None)
        } else {
            Region::check(offset, bytes, self.limit).map(Some)
        }
    }
    pub(crate) fn find(self, s: &impl Mmio, name: &[u8]) -> Result<Option<Region>> {
        if name.is_empty() || name.len() > 12 || name.contains(&0) {
            return Err(Error::Invalid(Invalid::Name));
        }
        let Some(table) = self.plugins else {
            return Ok(None);
        };
        // A descriptor is six words. Limit the entire walk even if two
        // plugins point to a shared or cyclic list.
        let mut remaining = self.limit / 24;
        for i in 0..table.bytes / PLUGIN_SIZE {
            let plugin = Window::new(s, table.index(i * PLUGIN_SIZE, PLUGIN_SIZE)?);
            let ops = read(&plugin, PLUGIN_OPS)?;
            if ops == 0 {
                continue;
            }
            let op = Region::check(ops, 72, self.limit)?.map(s);
            if op.read(BUILD_VERSION_LAST) >> 24 != 0 || op.read(BUILD_INFO) as u8 == 0 {
                continue;
            }
            let mut next = read(&op, BUFFERS)?;
            while next != 0 {
                if remaining == 0 {
                    return Err(Error::Device(Fault::LinkedList));
                }
                remaining -= 1;
                let d = Region::check(next, 24, self.limit)?.map(s);
                let mut key = [0; 12];
                for (i, bytes) in key.as_chunks_mut::<4>().0.iter_mut().enumerate() {
                    *bytes = d.read(NAME.at(i, 4)).to_le_bytes();
                }
                let len = key.iter().position(|&b| b == 0).unwrap_or(12);
                if name == &key[..len] {
                    return Region::check(read(&d, ADDRESS)?, read(&d, SIZE)?, self.limit)
                        .map(Some);
                }
                let following = read(&d, NEXT)?;
                if following == next {
                    return Err(Error::Device(Fault::LinkedList));
                }
                next = following;
            }
        }
        Ok(None)
    }
}
