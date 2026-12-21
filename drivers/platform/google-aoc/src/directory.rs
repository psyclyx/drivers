//! Runtime service discovery. linux: aoc_ipc_core_internal.h and
//! aoc_service_core.c. Decode little-endian packed fields bytewise.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use hw::{Barrier, DmaBuffer, Fence};
/// Published by firmware when the table is ready.
pub const MAGIC: u32 = 0xa0c0_0a0c;
/// Control block including the clock offset.
pub const CONTROL: usize = 140;
pub(crate) const CLOCK: usize = 132;
/// Minimum service stride.
pub const SERVICE: usize = 92;
/// linux: AOC_MAX_ENDPOINTS.
pub const MAX_SERVICES: usize = 200;
/// Queue slots begin with a 16-bit message length and six reserved bytes.
pub const PREFIX: usize = 8;
const BAD: Error = Error::Device(Fault::Directory);
const REGION: Error = Error::Device(Fault::Region);

/// Service transport.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Fixed-size slots, one message per slot.
    Queue,
    /// Byte stream with monotonic producer and consumer counts.
    Ring,
    /// Named shared buffer.
    Buffer,
}

/// Discovered control block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Firmware revision.
    pub firmware: u32,
    /// Hardware revision.
    pub hardware: u32,
    /// Firmware status.
    pub status: u32,
    /// Feature flags.
    pub features: u64,
    /// Number of published services.
    pub count: u16,
    /// Raw system-clock offset bits sampled at discovery. Use
    /// [`Controller::clock`](crate::Controller::clock) for a live value.
    pub clock_offset: u64,
}

/// An active half of a service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    pub(crate) header: usize,
    pub(crate) base: usize,
    pub(crate) size: u32,
    pub(crate) slots: u32,
}
impl Region {
    /// Absolute offset within the supplied memory.
    pub const fn offset(self) -> usize {
        self.base
    }
    /// Slot size for a queue or capacity of a ring.
    pub const fn size(self) -> u32 {
        self.size
    }
    /// Number of slots, one for rings.
    pub const fn slots(self) -> u32 {
        self.slots
    }
    /// Total backing bytes. Construction checks the product.
    pub const fn bytes(self) -> usize {
        self.size as usize * self.slots as usize
    }
}
/// Validated metadata, excluding live queue counters.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Service {
    /// Index in this generation of the table.
    pub index: u16,
    name: [u8; 32],
    name_len: u8,
    /// Firmware flags, including the service-specific low half.
    pub flags: u32,
    /// Type of both directions.
    pub kind: Kind,
    /// Mailbox route index from the flag word.
    pub irq: u8,
    /// Notify firmware on every ring write.
    pub push: bool,
    /// Firmware to host.
    pub up: Option<Region>,
    /// Host to firmware.
    pub down: Option<Region>,
}
impl Service {
    /// Firmware name without the terminating zero.
    pub fn name(&self) -> &[u8] {
        &self.name[..usize::from(self.name_len)]
    }
}
#[derive(Debug, Clone, Copy)]
pub(crate) struct Directory {
    pub base: usize,
    pub info: Info,
    table: usize,
    stride: usize,
    capacity: usize,
    end: usize,
}
fn word(src: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([src[i], src[i + 1], src[i + 2], src[i + 3]])
}
fn wide(src: &[u8], i: usize) -> u64 {
    u64::from(word(src, i)) | (u64::from(word(src, i + 4)) << 32)
}
/// Validate the range of a repeated structure before converting to a
/// native index or touching device memory.
pub(crate) fn extent(base: usize, size: u32, count: u32, capacity: usize) -> Option<usize> {
    let n = (size as usize).checked_mul(count as usize)?;
    base.checked_add(n).filter(|&end| end <= capacity)
}
pub(crate) fn ready(mem: &impl DmaBuffer, base: usize) -> bool {
    mem.sync_for_cpu(base, 4);
    mem.read_u32_le(base) == MAGIC
}
impl Directory {
    pub(crate) fn parse(
        mem: &impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        base: usize,
        capacity: usize,
    ) -> Result<Self> {
        if capacity > mem.len() || base > capacity || capacity - base < CONTROL || !ready(mem, base)
        {
            return Err(BAD);
        }
        h.fence(Fence::DmaRead);
        let mut data = [0; CONTROL];
        mem.sync_for_cpu(base, CONTROL);
        mem.read_bytes(base, &mut data);
        let count = word(&data, 24);
        let stride = word(&data, 28);
        let offset = word(&data, 32) as usize;
        if word(&data, 0) != MAGIC
            || !(1..=MAX_SERVICES).contains(&(count as usize))
            || stride < SERVICE as u32
            || !stride.is_multiple_of(4)
            || offset < CONTROL
            || !offset.is_multiple_of(4)
        {
            return Err(BAD);
        }
        let table = base.checked_add(offset).ok_or(BAD)?;
        let end = extent(table, stride, count, capacity).ok_or(BAD)?;
        let info = Info {
            firmware: word(&data, 4),
            hardware: word(&data, 8),
            status: word(&data, 12),
            features: wide(&data, 16),
            count: count as u16,
            clock_offset: wide(&data, CLOCK),
        };
        let dir = Self {
            base,
            table,
            end,
            info,
            stride: stride as usize,
            capacity,
        };
        dir.validate(mem)?;
        Ok(dir)
    }
    fn validate(&self, mem: &impl DmaBuffer) -> Result<()> {
        // Avoid a 6 KiB array of names on a kernel stack. Compare the full
        // strings on hash collisions, including names with long common prefixes.
        let mut seen = [0u16; MAX_SERVICES];
        for i in 0..self.info.count {
            let service = self.get(mem, i)?;
            let hash = service
                .name()
                .iter()
                .fold(0u16, |x, &y| x.rotate_left(5) ^ u16::from(y));
            for j in 0..i {
                if seen[usize::from(j)] == hash && self.get(mem, j)?.name() == service.name() {
                    return Err(Error::Device(Fault::Name));
                }
            }
            seen[usize::from(i)] = hash;
        }
        Ok(())
    }
    fn region(&self, header: usize, data: &[u8], kind: Kind) -> Result<Option<Region>> {
        let size = word(data, 4);
        let slots = word(data, 8);
        if slots == 0 {
            return Ok(None);
        }
        if size == 0
            || kind == Kind::Queue && size <= PREFIX as u32
            || kind == Kind::Ring && slots != 1
        {
            return Err(REGION);
        }
        let base = self
            .base
            .checked_add(word(data, 0) as usize)
            .ok_or(REGION)?;
        let end = extent(base, size, slots, self.capacity).ok_or(REGION)?;
        if base < self.base + CONTROL || base < self.end && end > self.table {
            return Err(REGION);
        }
        Ok(Some(Region {
            header,
            base,
            size,
            slots,
        }))
    }
    pub(crate) fn exclusive(
        &self,
        mem: &impl DmaBuffer,
        service: Service,
        target: Region,
    ) -> Result<Region> {
        let end = target.base + target.bytes();
        // Never expose an endpoint that aliases any other service, including
        // the opposite half of this service. Regions are already bounded.
        for i in 0..self.info.count {
            let peer = if i == service.index {
                service
            } else {
                self.get(mem, i)?
            };
            for other in [peer.up, peer.down].into_iter().flatten() {
                if other.header != target.header
                    && other.base < end
                    && target.base < other.base + other.bytes()
                {
                    return Err(REGION);
                }
            }
        }
        Ok(target)
    }
    pub(crate) fn get(&self, mem: &impl DmaBuffer, index: u16) -> Result<Service> {
        if index >= self.info.count {
            return Err(Error::Invalid(Invalid::Index));
        }
        let header = self.table + usize::from(index) * self.stride;
        let mut data = [0; SERVICE];
        mem.sync_for_cpu(header, SERVICE);
        mem.read_bytes(header, &mut data);
        let mut name = [0; 32];
        name.copy_from_slice(&data[..32]);
        let n = name
            .iter()
            .position(|&v| v == 0)
            .ok_or(Error::Device(Fault::Name))?;
        if n == 0 || name[31] != 0 {
            return Err(Error::Device(Fault::Name));
        }
        let flags = word(&data, 32);
        let kind = match ((flags >> 16) & 7) as u8 {
            0 => Kind::Queue,
            1 => Kind::Ring,
            2 => Kind::Buffer,
            v => return Err(Error::Unsupported(Unsupported::Service(v))),
        };
        let up = self.region(header + 36, &data[36..64], kind)?;
        let down = self.region(header + 64, &data[64..], kind)?;
        if up.is_none() && down.is_none() {
            return Err(REGION);
        }
        Ok(Service {
            index,
            name,
            name_len: n as u8,
            flags,
            kind,
            irq: ((flags >> 19) & 31) as u8,
            push: flags & (1 << 24) != 0,
            up,
            down,
        })
    }
}
