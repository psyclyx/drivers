//! AVS memory-map commands. Linux uses pool 3 for audio buffers.
//! linux: q6asm_memory_map_regions, afe_memory_map and adm_memory_map_regions.
use crate::{
    Command, Encoded, Error, Reply, Result, Service,
    wire::{Writer, get32, length16},
};
/// Required alignment and size quantum for AVS mappings.
pub const PAGE: u32 = 4096;
/// Consecutive map, response and unmap opcodes for a service.
pub const fn opcodes(service: Service) -> [u32; 3] {
    let base = match service {
        Service::Core => 0x0001_2924,
        Service::Afe => 0x0001_00ea,
        Service::Asm => 0x0001_0d92,
        Service::Adm => 0x0001_0322,
        Service::Lsm => 0x0001_2a7f,
    };
    [base, base + 1, base + 2]
}
/// Remote contiguous byte range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    /// DSP-visible start.
    pub address: u64,
    /// Length in bytes.
    pub bytes: u32,
}

impl Region {
    /// Check page constraints and address arithmetic.
    pub const fn check(self) -> Result<()> {
        if self.bytes == 0 {
            return Err(Error::Length);
        }
        if !self.bytes.is_multiple_of(PAGE) || !self.address.is_multiple_of(PAGE as u64) {
            return Err(Error::Alignment);
        }
        if self.address.checked_add(self.bytes as u64).is_none() {
            return Err(Error::Address);
        }
        Ok(())
    }
    /// Return a nonempty byte interval entirely within the region.
    /// No alignment is required for this operation.
    pub const fn subrange(self, offset: u32, bytes: u32) -> Option<Self> {
        if bytes == 0
            || offset > self.bytes
            || bytes > self.bytes - offset
            || self.address.checked_add(self.bytes as u64).is_none()
        {
            return None;
        }
        Some(Self {
            address: self.address + offset as u64,
            bytes,
        })
    }
    /// Compare two half-open intervals without adding their lengths to
    /// potentially high DSP addresses. Empty regions never overlap.
    pub const fn overlaps(self, other: Self) -> bool {
        if self.bytes == 0 || other.bytes == 0 {
            return false;
        }
        if self.address <= other.address {
            other.address - self.address < self.bytes as u64
        } else {
            self.address - other.address < other.bytes as u64
        }
    }
    /// Check whether a possibly unaligned subrange fits the mapping.
    pub const fn contains(self, other: Self) -> bool {
        if other.address < self.address || other.bytes > self.bytes || other.bytes == 0 {
            return false;
        }
        other.address - self.address <= (self.bytes - other.bytes) as u64
            && self.address.checked_add(self.bytes as u64).is_some()
    }
}
/// Shared memory pool.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Pool {
    /// External bus.
    External = 0,
    /// System memory.
    System = 1,
    /// Shared byte-addressable memory with 4 KiB pages.
    Shared = 3,
    /// Shared memory for multiple processor domains.
    MultiDomain = 4,
}

/// Map one or more AVS memory regions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Map<'a> {
    /// Handle owner.
    pub service: Service,
    /// Memory pool.
    pub pool: Pool,
    /// Regions are contiguous virtual addresses already mapped by the DSP.
    pub virtual_address: bool,
    /// Physical or virtual regions in logical order.
    pub regions: &'a [Region],
}

impl Command for Map<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if self.regions.is_empty() {
            return Err(Error::Length);
        }
        let mut w = Writer::new(dst);
        w.u16(self.pool as u16)?;
        w.u16(length16(self.regions.len())?)?;
        w.u32(u32::from(self.virtual_address))?;
        let mut expected = None;
        for &region in self.regions {
            region.check()?;
            if self.virtual_address && expected.is_some_and(|next| next != region.address) {
                return Err(Error::Address);
            }
            expected = region.address.checked_add(u64::from(region.bytes));
            w.u64(region.address)?;
            w.u32(region.bytes)?;
        }
        let [opcode, reply, _] = opcodes(self.service);
        Ok(Encoded::new(
            self.service,
            opcode,
            Reply::Service(reply),
            w.len(),
        ))
    }
}
/// Nonzero AVS mapping handle, local to one service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Handle {
    service: Service,
    value: core::num::NonZeroU32,
}
impl Handle {
    /// Validate a returned handle.
    pub const fn new(service: Service, raw: u32) -> Result<Self> {
        match core::num::NonZeroU32::new(raw) {
            Some(value) => Ok(Self { service, value }),
            None => Err(Error::Handle),
        }
    }
    /// Consume the mapped-region response payload.
    pub fn parse(service: Service, bytes: &[u8]) -> Result<Self> {
        Self::new(service, get32(bytes, 0)?)
    }
    /// Owning service.
    pub const fn service(self) -> Service {
        self.service
    }
    /// Value on the wire.
    pub const fn get(self) -> u32 {
        self.value.get()
    }
}
/// Release one mapping after all remote accesses have stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unmap {
    /// Mapping being released.
    pub handle: Handle,
}

impl Command for Unmap {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let service = self.handle.service;
        let mut w = Writer::new(dst);
        w.u32(self.handle.get())?;
        Ok(Encoded::new(
            service,
            opcodes(service)[2],
            Reply::Basic,
            w.len(),
        ))
    }
}
/// Out-of-band AVS parameter or topology buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct External {
    /// Handle of the containing mapping.
    pub handle: Handle,
    /// Valid bytes in the mapping.
    pub data: Region,
}

impl External {
    pub(crate) fn write(self, service: Service, w: &mut Writer<'_>) -> Result<()> {
        if self.handle.service() != service {
            return Err(Error::Handle);
        }
        if !self.data.address.is_multiple_of(32) {
            return Err(Error::Alignment);
        }
        if self.data.bytes == 0
            || self
                .data
                .address
                .checked_add(u64::from(self.data.bytes))
                .is_none()
        {
            return Err(Error::Address);
        }
        w.u64(self.data.address)?;
        w.u32(self.handle.get())
    }
}
