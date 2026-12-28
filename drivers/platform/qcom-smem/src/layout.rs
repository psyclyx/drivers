//! Bootloader partition directory. linux: smem.c,
//! qcom_smem_probe, qcom_smem_set_global_partition,
//! qcom_smem_enumerate_partitions and qcom_smem_get_item_count.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use hw::DmaBuffer;

/// Number of SMEM hosts. SM4350 stops at 14, SM8850 has a partition for
/// the SoCCP at 19 and the DCP at 22.
/// linux: SMEM_HOST_COUNT.
pub const HOSTS: usize = 30;
/// Two global host IDs designate a v12 global partition.
pub const GLOBAL: u16 = 0xfffe;
/// Maximum number of items without an SIII extension.
pub const ITEMS: u16 = 512;
pub(crate) const STATIC: usize = 208;
pub(crate) const GLOBAL_END: usize = STATIC + 16 * ITEMS as usize;
pub(crate) const HEADER: usize = 32;
const VERSION: usize = 64 + 7 * 4;
const INITIALIZED: usize = 192;
const TABLE_SIZE: usize = 4096;
const ENTRY: usize = 48;
const BAD: Error = Error::Device(Fault::Directory);
const CORRUPT: Error = Error::Device(Fault::Partition);

/// Partition selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// Shared by all processors.
    Global,
    /// Prefer this host's partition, falling back to global as Linux does.
    Remote(u16),
    /// Require a private partition, with no global fallback.
    Private(u16),
}

/// Global heap format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// Legacy static allocation table (SBL 11).
    Heap,
    /// Shared global partition (SBL 12).
    Partition,
}

/// Published firmware layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Global heap format.
    pub version: Version,
    /// Complete bootloader version word.
    pub sbl: u32,
    /// Exclusive item ID limit.
    pub items: u16,
    /// Bitmap of private peer partitions.
    pub private: u32,
}

#[derive(Debug, Copy, Clone)]
pub(crate) struct Partition {
    pub(crate) base: u32,
    pub(crate) size: u32,
    pub(crate) line: u32,
}
impl Partition {
    pub(crate) fn range(self) -> core::ops::Range<usize> {
        self.base as usize..(self.base + self.size) as usize
    }
    fn inspect(self, mem: &impl DmaBuffer, a: u16, b: u16) -> Result<()> {
        let p = self.base as usize;
        mem.sync_for_cpu(p, HEADER);
        if mem.read_u32_le(p) != u32::from_le_bytes(*b"$PRT")
            || mem.read_u16_le(p + 4) != a
            || mem.read_u16_le(p + 6) != b
            || mem.read_u32_le(p + 8) != self.size
        {
            return Err(CORRUPT);
        }
        self.free(mem).map(|_| ())
    }
    pub(crate) fn free(self, mem: &impl DmaBuffer) -> Result<core::ops::Range<usize>> {
        let p = self.base as usize;
        mem.sync_for_cpu(p + 12, 8);
        let bottom = mem.read_u32_le(p + 12) as usize;
        let top = mem.read_u32_le(p + 16) as usize;
        if !bottom.is_multiple_of(4)
            || !top.is_multiple_of(4)
            || bottom < HEADER
            || bottom > top
            || top > self.size as usize
        {
            return Err(CORRUPT);
        }
        Ok(p + bottom..p + top)
    }
}
pub(crate) struct Layout {
    pub(crate) info: Info,
    private: [Option<Partition>; HOSTS],
    global: Option<Partition>,
    pub(crate) limit: usize,
}
impl Layout {
    pub(crate) fn parse(mem: &impl DmaBuffer, local: u16) -> Result<Self> {
        mem.sync_for_cpu(0, STATIC);
        if mem.read_u32_le(INITIALIZED) != 1 || mem.read_u32_le(INITIALIZED + 12) != 0 {
            return Err(Error::Device(Fault::Uninitialized));
        }
        let sbl = mem.read_u32_le(VERSION);
        let version = match (sbl >> 16) as u16 {
            11 if mem.len() >= GLOBAL_END => Version::Heap,
            11 => return Err(BAD),
            12 => Version::Partition,
            v => return Err(Error::Unsupported(Unsupported::Version(v))),
        };
        let mut result = Self {
            info: Info {
                version,
                sbl,
                items: ITEMS,
                private: 0,
            },
            private: [None; HOSTS],
            global: None,
            limit: mem.len(),
        };
        let table = mem.len() - TABLE_SIZE;
        mem.sync_for_cpu(table, TABLE_SIZE);
        if mem.read_u32_le(table) != u32::from_le_bytes(*b"$TOC") {
            return if version == Version::Heap {
                Ok(result)
            } else {
                Err(BAD)
            };
        }
        let format = mem.read_u32_le(table + 4);
        if format != 1 {
            return Err(Error::Unsupported(Unsupported::Table(format)));
        }
        let count = mem.read_u32_le(table + 8) as usize;
        if count > (TABLE_SIZE - HEADER) / ENTRY {
            return Err(BAD);
        }
        result.limit = table;
        for i in 0..count {
            let entry = table + HEADER + ENTRY * i;
            let base = mem.read_u32_le(entry);
            let size = mem.read_u32_le(entry + 4);
            if base == 0 || size == 0 {
                continue;
            }
            let first = mem.read_u16_le(entry + 12);
            let second = mem.read_u16_le(entry + 14);
            let global = first == GLOBAL && second == GLOBAL && version == Version::Partition;
            if !global && first != local && second != local {
                continue;
            }
            let start = base as usize;
            let min = if version == Version::Heap {
                GLOBAL_END
            } else {
                STATIC
            };
            if start < min
                || !size.is_multiple_of(4)
                || size < HEADER as u32
                || start > table
                || size as usize > table - start
                || !start.is_multiple_of(4)
            {
                return Err(BAD);
            }
            let line = mem.read_u32_le(entry + 16);
            if line != 0 && !line.is_power_of_two() {
                return Err(BAD);
            }
            let part = Partition { base, size, line };
            if result
                .parts()
                .any(|v| v.range().start < part.range().end && part.range().start < v.range().end)
            {
                return Err(BAD);
            }
            part.inspect(mem, first, second)?;
            if global {
                if result.global.replace(part).is_some() {
                    return Err(BAD);
                }
            } else {
                let peer = if first == local { second } else { first };
                if peer as usize >= HOSTS || result.private[peer as usize].replace(part).is_some() {
                    return Err(BAD);
                }
                result.info.private |= 1 << peer;
            }
            result.limit = result.limit.min(start);
        }
        if version == Version::Partition {
            if result.global.is_none() {
                return Err(BAD);
            }
            let info = table + HEADER + ENTRY * count;
            if mem.len() - info >= 18 && mem.read_u32_le(info) == u32::from_le_bytes(*b"SIII") {
                result.info.items = mem.read_u16_le(info + 16);
                if result.info.items < 8 {
                    return Err(BAD);
                }
            }
        }
        Ok(result)
    }
    fn parts(&self) -> impl Iterator<Item = Partition> + '_ {
        self.private.iter().flatten().copied().chain(self.global)
    }
    pub(crate) fn select(&self, t: Target) -> Result<Option<Partition>> {
        let peer = match t {
            Target::Global => return Ok(self.global),
            Target::Remote(h) | Target::Private(h) => usize::from(h),
        };
        let part = *self
            .private
            .get(peer)
            .ok_or(Error::Invalid(Invalid::Host))?;
        if matches!(t, Target::Private(_)) && part.is_none() {
            return Err(Error::Invalid(Invalid::Host));
        }
        Ok(part.or(self.global))
    }
}
