//! SMEM item traversal and append-only allocation. linux: smem.c,
//! qcom_smem_get_private, qcom_smem_alloc_private and v11 global heap.
use crate::{
    Error, Fault, Invalid, Item, Result, Unsupported,
    layout::{GLOBAL_END, HEADER, Layout, Partition, STATIC, Target},
};
use hw::{Barrier, DmaBuffer, Fence};

const ENTRY: usize = 16;
const CANARY: u16 = 0xa5a5;
const FREE: usize = 196;
const AVAILABLE: usize = 200;
const BAD: Error = Error::Device(Fault::Entry);
const SPACE: Error = Error::Invalid(Invalid::Space);

/// Size including alignment, excluding the item header.
pub(crate) fn padded(size: usize) -> Result<u32> {
    let bad = Error::Invalid(Invalid::Size);
    let size = u32::try_from(size).map_err(|_| bad)?;
    if size == 0 {
        return Err(bad);
    }
    size.checked_next_multiple_of(8).ok_or(bad)
}
/// Checked offsets for a forward-growing entry. Returns the payload
/// offset and the start of the following header.
pub(crate) fn forward(header: usize, pad: u16, size: u32, end: usize) -> Option<(usize, usize)> {
    let start = header.checked_add(ENTRY + usize::from(pad))?;
    let next = start.checked_add(size as usize)?;
    (next <= end && size != 0).then_some((start, next))
}
/// Record header in either region.
struct Record {
    id: u16,
    size: u32,
    data_pad: u16,
    header_pad: u16,
}
impl Record {
    fn read(mem: &impl DmaBuffer, i: usize) -> Result<Self> {
        if !i.is_multiple_of(4) {
            return Err(BAD);
        }
        mem.sync_for_cpu(i, ENTRY);
        if mem.read_u16_le(i) != CANARY {
            return Err(Error::Device(Fault::Canary));
        }
        let r = Self {
            id: mem.read_u16_le(i + 2),
            size: mem.read_u32_le(i + 4),
            data_pad: mem.read_u16_le(i + 8),
            header_pad: mem.read_u16_le(i + 10),
        };
        if u32::from(r.data_pad) >= r.size {
            return Err(BAD);
        }
        Ok(r)
    }
    fn item(&self, mem: &impl DmaBuffer, start: usize, cached: bool) -> Item {
        Item {
            base: mem.bus_addr(),
            start: start as u32,
            length: self.size - u32::from(self.data_pad),
            cached,
        }
    }
}
fn find(mem: &impl DmaBuffer, p: Partition, id: u16, limit: u16) -> Result<Option<Item>> {
    let free = p.free(mem)?;
    let mut addr = p.base as usize + HEADER;
    let mut entries = 0;
    while addr < free.start {
        if free.start - addr < ENTRY || entries >= limit {
            return Err(BAD);
        }
        let r = Record::read(mem, addr)?;
        let (start, next) = forward(addr, r.header_pad, r.size, free.start).ok_or(BAD)?;
        if r.id == id {
            return Ok(Some(r.item(mem, start, false)));
        }
        entries += 1;
        addr = next;
    }
    // In the cached heap, the header follows the item and is padded to a
    // full cache line. The offset points to the lowest occupied byte.
    let stride = ENTRY.max(p.line as usize);
    addr = p.range().end;
    while addr > free.end {
        if addr - free.end < stride || entries >= limit {
            return Err(BAD);
        }
        let header = addr - stride;
        let r = Record::read(mem, header)?;
        let start = header
            .checked_sub(r.size as usize)
            .filter(|&v| v >= free.end)
            .ok_or(BAD)?;
        if r.id == id {
            return Ok(Some(r.item(mem, start, true)));
        }
        entries += 1;
        addr = start;
    }
    Ok(None)
}
fn append(
    mem: &mut impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    p: Partition,
    id: u16,
    size: usize,
) -> Result<Item> {
    let free = p.free(mem)?;
    let len = padded(size)?;
    let addr = free.start;
    let (start, end) = forward(addr, 0, len, free.end).ok_or(SPACE)?;
    mem.write_u16_le(addr, CANARY);
    mem.write_u16_le(addr + 2, id);
    mem.write_u32_le(addr + 4, len);
    mem.write_u16_le(addr + 8, (len - size as u32) as u16);
    mem.write_u16_le(addr + 10, 0);
    mem.write_u32_le(addr + 12, 0);
    mem.zero(start, len as usize);
    mem.sync_for_device(addr, end - addr);
    h.fence(Fence::DmaWrite);
    let offset = p.base as usize + 12;
    mem.write_u32_le(offset, end as u32 - p.base);
    mem.sync_for_device(offset, 4);
    Ok(Item {
        base: mem.bus_addr(),
        start: start as u32,
        length: size as u32,
        cached: false,
    })
}

fn legacy_free(mem: &impl DmaBuffer, limit: usize) -> Result<core::ops::Range<usize>> {
    mem.sync_for_cpu(FREE, 8);
    let start = mem.read_u32_le(FREE) as usize;
    let bytes = mem.read_u32_le(AVAILABLE) as usize;
    if start < GLOBAL_END || start > limit || bytes > limit - start {
        return Err(Error::Device(Fault::Partition));
    }
    Ok(start..start + bytes)
}
fn legacy_get(mem: &impl DmaBuffer, id: u16, limit: usize) -> Result<Option<Item>> {
    let h = STATIC + usize::from(id) * ENTRY;
    mem.sync_for_cpu(h, ENTRY);
    if mem.read_u32_le(h) == 0 {
        return Ok(None);
    }
    let aux = mem.read_u32_le(h + 12) & !3;
    if aux != 0 && u64::from(aux) != mem.bus_addr().0 {
        return Err(Error::Unsupported(Unsupported::Auxiliary(aux)));
    }
    let start = mem.read_u32_le(h + 4) as usize;
    let len = mem.read_u32_le(h + 8) as usize;
    if (id >= 8 && start < GLOBAL_END) || len == 0 || start > limit || len > limit - start {
        return Err(BAD);
    }
    Ok(Some(Item {
        base: mem.bus_addr(),
        start: start as u32,
        length: len as u32,
        cached: false,
    }))
}
fn legacy_append(
    mem: &mut impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    id: u16,
    size: usize,
    limit: usize,
) -> Result<Item> {
    let n = padded(size)?;
    let range = legacy_free(mem, limit)?;
    if range.len() < n as usize {
        return Err(SPACE);
    }
    let start = range.start;
    let header = STATIC + usize::from(id) * ENTRY;
    mem.zero(start, n as usize);
    mem.sync_for_device(start, n as usize);
    mem.write_u32_le(header + 4, start as u32);
    mem.write_u32_le(header + 8, n);
    mem.write_u32_le(header + 12, 0);
    mem.sync_for_device(header + 4, 12);
    h.fence(Fence::DmaWrite);
    mem.write_u32_le(header, 1);
    mem.sync_for_device(header, 4);
    mem.write_u32_le(FREE, start as u32 + n);
    mem.write_u32_le(AVAILABLE, range.len() as u32 - n);
    mem.sync_for_device(FREE, 8);
    Ok(Item {
        base: mem.bus_addr(),
        start: start as u32,
        length: n,
        cached: false,
    })
}
impl Layout {
    pub(crate) fn get(&self, mem: &impl DmaBuffer, t: Target, id: u16) -> Result<Option<Item>> {
        if id >= self.info.items {
            return Err(Error::Invalid(Invalid::Item));
        }
        match self.select(t)? {
            Some(p) => find(mem, p, id, self.info.items),
            None => legacy_get(mem, id, self.limit),
        }
    }
    pub(crate) fn allocate(
        &self,
        mem: &mut impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        t: Target,
        id: u16,
        size: usize,
        ensure: bool,
    ) -> Result<Item> {
        if id < 8 {
            return Err(Error::Invalid(Invalid::Item));
        }
        let len = padded(size)?;
        let part = self.select(t)?;
        if let Some(existing) = self.get(mem, t, id)? {
            if !ensure {
                return Err(Error::Invalid(Invalid::Exists));
            }
            if existing.len() != if part.is_some() { size } else { len as usize } {
                return Err(Error::Device(Fault::Size));
            }
            return Ok(existing);
        }
        match part {
            Some(p) => append(mem, h, p, id, size),
            None => legacy_append(mem, h, id, size, self.limit),
        }
    }
    pub(crate) fn free(&self, mem: &impl DmaBuffer, t: Target) -> Result<usize> {
        match self.select(t)? {
            Some(p) => Ok(p.free(mem)?.len()),
            None => Ok(legacy_free(mem, self.limit)?.len()),
        }
    }
}
