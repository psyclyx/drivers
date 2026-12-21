//! Partition the window as in linux: ramoops_probe and ramoops_init_przs.
use crate::{Error, Invalid, Result, Unsupported, regs::DATA, wire::MAGIC};

/// A retained record in the mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Section {
    /// Indexed panic or oops slot.
    Dump(usize),
    /// Streaming console.
    Console,
    /// Shared (index zero) or per-CPU trace.
    Trace(usize),
    /// Userspace persistent messages.
    Pmsg,
}

/// Zone sizes in bytes. Zero disables a section. As in ramoops_probe,
/// each requested size is rounded down to a power of two.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sections {
    /// Requested size of each dump slot.
    pub record: usize,
    /// Console log.
    pub console: usize,
    /// Space for all raw trace records.
    pub trace: usize,
    /// Number of trace zones. Zero selects a single shared zone.
    pub trace_zones: u16,
    /// LINUX_VERSION_CODE for the raw trace signature.
    pub trace_version: u32,
    /// User messages.
    pub pmsg: usize,
}

/// Position of one zone in the supplied memory aperture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Bytes mapped from the base.
    pub mapped: usize,
    /// Byte offset of the zone header.
    pub offset: usize,
    /// Bytes assigned to this zone, including the header.
    pub bytes: usize,
    /// Kernel version for trace records, zero for other zones.
    pub salt: u32,
}
impl Config {
    /// Check the entire zone before calculating any mapped address.
    pub fn capacity(self) -> Result<u32> {
        if self.offset & 3 != 0
            || self.bytes <= DATA.offset
            || self
                .offset
                .checked_add(self.bytes)
                .is_none_or(|end| end > self.mapped)
            || self.salt ^ MAGIC == u32::MAX
        {
            return Err(Error::Invalid(Invalid::Mapping));
        }
        let n = self.bytes - DATA.offset;
        if n > i32::MAX as usize {
            return Err(Error::Unsupported(Unsupported::Capacity));
        }
        Ok(n as u32)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Group {
    offset: usize,
    bytes: usize,
    count: usize,
}
impl Group {
    fn allocate(cursor: &mut usize, mapped: usize, bytes: usize, count: usize) -> Result<Self> {
        let offset = *cursor;
        let bytes = bytes.checked_div(count).unwrap_or(0) & !1;
        if count != 0 {
            if bytes & 3 != 0 {
                return Err(Error::Unsupported(Unsupported::Alignment));
            }
            Config {
                mapped,
                offset,
                bytes,
                salt: 0,
            }
            .capacity()?;
            *cursor = offset
                .checked_add(bytes * count)
                .filter(|end| *end <= mapped)
                .ok_or(BAD)?;
        }
        Ok(Self {
            offset,
            bytes,
            count,
        })
    }
    fn config(self, mapped: usize, index: usize, salt: u32) -> Result<Config> {
        if index >= self.count {
            return Err(Error::Invalid(Invalid::Zone));
        }
        Ok(Config {
            mapped,
            offset: self.offset + self.bytes * index,
            bytes: self.bytes,
            salt,
        })
    }
}
const BAD: Error = Error::Invalid(Invalid::Mapping);
fn floor(n: usize) -> usize {
    if n == 0 { 0 } else { 1 << n.ilog2() }
}

/// Validated section placement. ECC-free, with aligned 32-bit headers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    mapped: usize,
    dumps: Group,
    console: Group,
    traces: Group,
    pmsg: Group,
    trace_version: u32,
}
impl Layout {
    /// Split the remaining dump area evenly between whole dump slots.
    pub fn new(mapped: usize, s: Sections) -> Result<Self> {
        let console = floor(s.console);
        let trace = floor(s.trace);
        let pmsg = floor(s.pmsg);
        let record = floor(s.record);
        let room = mapped
            .checked_sub(console)
            .and_then(|x| x.checked_sub(trace))
            .and_then(|x| x.checked_sub(pmsg))
            .ok_or(BAD)?;
        let mut offset = 0;
        let dumps = room.checked_div(record).unwrap_or(0);
        if (record != 0 && room != 0 && dumps == 0)
            || (dumps == 0 && console == 0 && trace == 0 && pmsg == 0)
        {
            return Err(BAD);
        }
        let dumps = Group::allocate(&mut offset, mapped, room, dumps)?;
        let console = Group::allocate(&mut offset, mapped, console, usize::from(console != 0))?;
        let count = if trace == 0 {
            0
        } else {
            usize::from(s.trace_zones.max(1))
        };
        if trace != 0 && s.trace_version ^ MAGIC == u32::MAX {
            return Err(BAD);
        }
        let traces = Group::allocate(&mut offset, mapped, trace, count)?;
        let pmsg = Group::allocate(&mut offset, mapped, pmsg, usize::from(pmsg != 0))?;
        Ok(Self {
            mapped,
            dumps,
            console,
            traces,
            pmsg,
            trace_version: s.trace_version,
        })
    }
    /// Number of dump slots.
    pub const fn dumps(self) -> usize {
        self.dumps.count
    }
    /// Number of raw trace zones.
    pub const fn traces(self) -> usize {
        self.traces.count
    }
    /// Return an independent zone within this layout.
    pub fn zone(self, section: Section) -> Result<Config> {
        let (group, index, salt) = match section {
            Section::Dump(i) => (self.dumps, i, 0),
            Section::Console => (self.console, 0, 0),
            Section::Trace(i) => (self.traces, i, self.trace_version),
            Section::Pmsg => (self.pmsg, 0, 0),
        };
        group.config(self.mapped, index, salt)
    }
    /// Next slot in cyclic dump order.
    pub fn next_dump(self, index: usize) -> Result<usize> {
        if index >= self.dumps.count {
            return Err(Error::Invalid(Invalid::Zone));
        }
        Ok(if index + 1 == self.dumps.count {
            0
        } else {
            index + 1
        })
    }
}
