use crate::{Change, Domain, Invalid, Provider, Result, error::failed};
use gcip::image::{Backing, Config, Flags, Mapping, Region, Target};
use hw::{Hal, Segment};

/// Permissions from the processor's perspective.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// Readable memory.
    Read,
    /// Readable and writable memory.
    ReadWrite,
    /// Read-only register aperture.
    Register,
    /// Read/write register aperture.
    RegisterWrite,
}
impl Access {
    /// Requires memory attributes suitable for device registers.
    pub const fn mmio(self) -> bool {
        matches!(self, Self::Register | Self::RegisterWrite)
    }
    /// The processor may write this mapping.
    pub const fn writable(self) -> bool {
        matches!(self, Self::ReadWrite | Self::RegisterWrite)
    }
    fn from_flags(flags: Flags) -> Self {
        match (
            flags.contains(Flags::MMIO),
            flags.contains(Flags::READ_ONLY),
        ) {
            (false, true) => Self::Read,
            (false, false) => Self::ReadWrite,
            (true, true) => Self::Register,
            (true, false) => Self::RegisterWrite,
        }
    }
}

/// One validated page-aligned mapping. Keep the physical grant pinned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grant {
    device: u64,
    physical: u64,
    bytes: u32,
    access: Access,
}
impl Grant {
    const EMPTY: Self = Self {
        device: 0,
        physical: 0,
        bytes: 0,
        access: Access::Read,
    };
    /// Construct a nonempty, aligned 36-bit allocation.
    pub fn new(device: u64, physical: u64, bytes: u32, access: Access) -> Result<Self> {
        let a = Region::new(device, bytes).map_err(Invalid::Image)?;
        let b = Region::new(physical, bytes).map_err(Invalid::Image)?;
        if device == 0 || !a.paged() || !b.paged() {
            return Err(Invalid::Grant.into());
        }
        Ok(Self {
            device,
            physical,
            bytes,
            access,
        })
    }
    /// Processor address.
    pub const fn device(self) -> u64 {
        self.device
    }
    /// Independent physical grant.
    pub const fn physical(self) -> u64 {
        self.physical
    }
    /// Number of bytes.
    pub const fn bytes(self) -> u32 {
        self.bytes
    }
    /// Allowed processor accesses.
    pub const fn access(self) -> Access {
        self.access
    }
    /// Entirely covered payload and compatible permissions.
    #[inline]
    pub const fn allows(self, segment: Segment, write: bool) -> bool {
        !segment.is_empty()
            && !self.access.mmio()
            && (!write || self.access.writable())
            && segment.addr.0 >= self.device
            && segment.len <= self.bytes
            && segment.addr.0 - self.device <= (self.bytes - segment.len) as u64
    }
    /// Intersects a reserved physical extent.
    pub const fn overlaps(self, r: Region) -> bool {
        self.physical < r.end() && r.start() < self.physical + self.bytes as u64
    }
    /// Physical overlap, even across independent device address spaces.
    pub const fn aliases(self, other: Self) -> bool {
        self.physical < other.physical + other.bytes as u64
            && other.physical < self.physical + self.bytes as u64
    }
    /// Conflicting device addresses or physical aliases.
    pub const fn conflicts(self, other: Self) -> bool {
        (self.device < other.device + other.bytes as u64
            && other.device < self.device + self.bytes as u64)
            || self.aliases(other)
    }
    /// Demand an exact approved extent and permissions. Scratch storage
    /// uses only the physical address from the caller.
    pub fn covers(self, mapping: Mapping) -> bool {
        self.device == mapping.device.start()
            && self.bytes == mapping.device.bytes()
            && self.access == Access::from_flags(mapping.flags)
            && match mapping.backing {
                Backing::Fixed(physical) => {
                    self.physical == physical.start() && self.bytes == physical.bytes()
                }
                Backing::Scratch(_) => true,
            }
    }
}

/// Which image regions the host owns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Import {
    /// Firmware context, scratch plus host-visible shared mappings.
    Host,
    /// DSP virtual context, only private writable work buffers. Its
    /// shared configuration, system pages and code are mapped separately.
    Scratch,
}

/// Installation progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// A plan that can still be edited.
    Draft,
    /// An attempted install must be unwound before editing or retrying.
    Binding,
    /// Published domain.
    Active,
    /// A partial detach can be resumed.
    Releasing,
}

/// Fixed-capacity domain plan and live ownership record.
///
/// Add protected entries first, then the payload list exactly once. The
/// plan rejects overlapping device addresses, same-domain physical aliases
/// and implicit enlargement of firmware authority.
pub struct Lease<const N: usize> {
    domain: Domain,
    target: Target,
    entries: [Grant; N],
    count: usize,
    payload: Option<usize>,
    attempted: usize,
    attached: bool,
    stage: Stage,
}
impl<const N: usize> Lease<N> {
    /// Empty inactive plan. The provider owns the identity allocation.
    pub const fn new(target: Target, domain: Domain) -> Self {
        Self {
            target,
            domain,
            entries: [Grant::EMPTY; N],
            count: 0,
            payload: None,
            attempted: 0,
            attached: false,
            stage: Stage::Draft,
        }
    }
    /// Current progress.
    pub const fn stage(&self) -> Stage {
        self.stage
    }
    /// Domain being installed.
    pub const fn domain(&self) -> Domain {
        self.domain
    }
    /// Entries in publication order.
    pub fn grants(&self) -> &[Grant] {
        &self.entries[..self.count]
    }
    /// User data permissions only.
    pub fn payloads(&self) -> &[Grant] {
        &self.entries[self.payload.unwrap_or(self.count)..self.count]
    }
    /// A complete live user buffer inside one authorized grant.
    #[inline]
    pub fn allows(&self, segment: Segment, write: bool) -> bool {
        self.stage == Stage::Active && self.payloads().iter().any(|g| g.allows(segment, write))
    }
    fn draft(&self) -> Result<()> {
        if self.stage != Stage::Draft || self.payload.is_some() {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Add an independently supplied code, configuration or I/O region.
    pub fn add(&mut self, grant: Grant) -> Result<()> {
        self.draft()?;
        if self.count >= N {
            return Err(Invalid::Capacity.into());
        }
        if self.target == Target::Dsp && grant.device + u64::from(grant.bytes) > 1 << 32 {
            return Err(Invalid::Grant.into());
        }
        if self.grants().iter().any(|g| grant.conflicts(*g)) {
            return Err(Invalid::Overlap.into());
        }
        self.entries[self.count] = grant;
        self.count += 1;
        Ok(())
    }
    fn batch(&mut self, f: impl FnOnce(&mut Self) -> Result<()>) -> Result<()> {
        self.draft()?;
        let count = self.count;
        if let Err(e) = f(self) {
            self.count = count;
            return Err(e);
        }
        Ok(())
    }
    /// Check and add every host-owned entry in wire order. Both missing
    /// and surplus grants fail before modifying the plan.
    pub fn import(&mut self, cfg: &Config, mode: Import, grants: &[Grant]) -> Result<()> {
        self.batch(|this| {
            let count = if mode == Import::Host {
                cfg.slots()
            } else {
                cfg.scratch_count()
            };
            let mut supplied = grants.iter();
            for i in 0..count {
                if let Some(mapping) = cfg.host(i).map_err(Invalid::Image)? {
                    let grant = supplied.next().ok_or(Invalid::Grant)?;
                    if !grant.covers(mapping) {
                        return Err(Invalid::Grant.into());
                    }
                    this.add(*grant)?;
                }
            }
            if supplied.next().is_some() {
                return Err(Invalid::Grant.into());
            }
            Ok(())
        })
    }
    /// Append unprivileged data grants and seal the plan against edits.
    /// Never expose physical aliases of system-wide protected regions.
    pub fn payload(&mut self, grants: &[Grant]) -> Result<()> {
        let first = self.count;
        self.batch(|this| {
            for grant in grants {
                if grant.access.mmio() {
                    return Err(Invalid::Grant.into());
                }
                this.add(*grant)?;
            }
            Ok(())
        })?;
        self.payload = Some(first);
        Ok(())
    }
    /// Install translations and attach. Call `release` after cancellation
    /// or any failure before attempting another bind.
    pub async fn bind<H: Hal + ?Sized>(&mut self, h: &H, p: &mut impl Provider) -> Result<()> {
        if self.stage != Stage::Draft {
            return Err(Invalid::State.into());
        }
        self.stage = Stage::Binding;
        for i in 0..self.count {
            self.attempted = i + 1;
            p.apply(h, Change::Map(self.domain, self.entries[i]))
                .await
                .map_err(failed)?;
        }
        self.attached = true;
        p.apply(h, Change::Attach(self.domain))
            .await
            .map_err(failed)?;
        self.stage = Stage::Active;
        Ok(())
    }
    /// Detach before removing translations in reverse order. A failed
    /// operation stays recorded and is the first operation on retry.
    pub async fn release<H: Hal + ?Sized>(&mut self, h: &H, p: &mut impl Provider) -> Result<()> {
        self.stage = Stage::Releasing;
        if self.attached {
            p.apply(h, Change::Detach(self.domain))
                .await
                .map_err(failed)?;
            self.attached = false;
        }
        while self.attempted != 0 {
            let i = self.attempted - 1;
            p.apply(h, Change::Unmap(self.domain, self.entries[i]))
                .await
                .map_err(failed)?;
            self.attempted = i;
        }
        self.stage = Stage::Draft;
        Ok(())
    }
}
