//! Linux msm_audio_ion_get_phys, msm_audio_ion_probe and fastrpc_mmap_create.
use crate::{
    Invalid, Result,
    error::{ALIAS, PAGES, WINDOW},
};
use hw::{BusAddr, DmaBuffer, Segment};
use iommu::{Domain, Prot};

/// Caller-authorized IOVA aperture for one already attached stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    base: u32,
    bytes: u64,
    tag: u32,
}
impl Window {
    /// Audio stream tag from the stream identifier masked by the
    /// firmware SID mask. Use `u32::MAX` for the unmasked variant.
    pub fn audio(base: u32, bytes: u64, sid: u32, mask: u32) -> Result<Self> {
        let tag = sid & mask;
        BusAddr(u64::from(base))
            .with_tag32(tag, bytes)
            .ok_or(WINDOW)?;
        Ok(Self { base, bytes, tag })
    }
    /// FastRPC uses the low four bits of the attached context's SID.
    pub fn fastrpc(base: u32, bytes: u64, sid: u32) -> Result<Self> {
        Self::audio(base, bytes, sid, 0xf)
    }
    /// FastRPC on chips with `qcom,dsp-iova-format`, such as SM8850: the
    /// number of the context bank is at bit 56, not at bit 32.
    /// linux: SID_POS_IN_IOVA in dsp/fastrpc_shared.h
    pub fn fastrpc_wide(base: u32, bytes: u64, bank: u8) -> Result<Self> {
        Self::audio(base, bytes, u32::from(bank) << 24, u32::MAX)
    }
    /// High word carried in firmware addresses.
    pub const fn tag(self) -> u32 {
        self.tag
    }
    /// Beginning of the untagged aperture.
    pub const fn base(self) -> u32 {
        self.base
    }
    /// End-exclusive untagged address. This may be exactly 2^32.
    pub const fn end(self) -> u64 {
        self.base as u64 + self.bytes
    }
    /// Verify a nonempty, complete range and apply the firmware tag.
    pub fn address(self, iova: u32, bytes: u64) -> Result<BusAddr> {
        let raw = BusAddr(u64::from(iova));
        let addr = raw.with_tag32(self.tag, bytes).ok_or(WINDOW)?;
        if iova < self.base || raw.0 + bytes > self.end() {
            return Err(WINDOW);
        }
        Ok(addr)
    }
    pub(crate) fn check(self, domain: &impl Domain) -> Result<u64> {
        let granule = domain.page_sizes().granule().ok_or(WINDOW)?;
        if !(1..=64).contains(&domain.iova_bits())
            || granule < 4096
            || !u64::from(self.base).is_multiple_of(granule)
            || !self.bytes.is_multiple_of(granule)
            || self.end() > 1 << domain.iova_bits().min(32)
        {
            return Err(WINDOW);
        }
        Ok(granule)
    }
}

/// Host placement and mapping policy for an entire buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    /// Untagged start address chosen by the host IOVA allocator.
    pub iova: u32,
    /// Device access rights. Instruction fetch is always disabled.
    pub permissions: Prot,
    /// Physical pages in buffer order, exactly covering its length. If
    /// empty, the original bus range must already be physically contiguous.
    pub physical: &'a [Segment],
}
impl Request<'_> {
    /// A contiguous physical allocation.
    pub const fn contiguous(iova: u32, permissions: Prot) -> Self {
        Self {
            iova,
            permissions,
            physical: &[],
        }
    }
}

/// Completed translation. Valid until the owner begins withdrawal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// Address in the attached SMMU domain.
    pub iova: BusAddr,
    /// Address with the firmware context tag.
    pub tagged: BusAddr,
    /// Length of the complete buffer.
    pub bytes: u32,
    /// Installed SMMU permissions.
    pub permissions: Prot,
}

#[derive(Clone, Copy)]
pub(crate) struct Plan<'a> {
    pub mapping: Mapping,
    pub original: Segment,
    physical: &'a [Segment],
}

pub(crate) fn checked(s: Segment, granule: u64) -> Result<()> {
    if s.is_empty()
        || !s.addr.is_aligned(granule)
        || !u64::from(s.len).is_multiple_of(granule)
        || s.addr.0.checked_add(u64::from(s.len)).is_none()
    {
        return Err(PAGES);
    }
    Ok(())
}
pub(crate) fn overlaps(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
impl<'a> Plan<'a> {
    pub(crate) fn new(
        window: Window,
        granule: u64,
        req: Request<'a>,
        buffer: &impl DmaBuffer,
    ) -> Result<Self> {
        let permissions = req.permissions.with(Prot::NOEXEC);
        if !permissions.grants_access()
            || permissions
                .without(Prot::RW | Prot::CACHE | Prot::PRIV | Prot::NOEXEC)
                .0
                != 0
        {
            return Err(Invalid::Permission.into());
        }
        let bytes = u32::try_from(buffer.len()).map_err(|_| PAGES)?;
        let original = Segment::new(buffer.bus_addr(), bytes);
        checked(original, granule)?;
        if !u64::from(req.iova).is_multiple_of(granule) {
            return Err(PAGES);
        }
        let mapping = Mapping {
            iova: BusAddr(u64::from(req.iova)),
            tagged: window.address(req.iova, u64::from(bytes))?,
            bytes,
            permissions,
        };
        let plan = Self {
            mapping,
            original,
            physical: req.physical,
        };
        let mut len = 0u32;
        for (i, &s) in req.physical.iter().enumerate() {
            checked(s, granule)?;
            len = len.checked_add(s.len).ok_or(PAGES)?;
            if len > bytes {
                return Err(PAGES);
            }
            if req.physical[..i].iter().any(|&old| overlaps(old, s)) {
                return Err(ALIAS);
            }
        }
        if !req.physical.is_empty() && len != bytes {
            return Err(PAGES);
        }
        Ok(plan)
    }
    pub(crate) fn segments(&self) -> &[Segment] {
        if self.physical.is_empty() {
            core::slice::from_ref(&self.original)
        } else {
            self.physical
        }
    }
    fn range(&self) -> Segment {
        Segment::new(self.mapping.iova, self.mapping.bytes)
    }
    pub(crate) fn aliases(&self, other: &Self) -> bool {
        overlaps(self.range(), other.range())
            || overlaps(self.original, other.original)
            || self
                .segments()
                .iter()
                .any(|&p| other.segments().iter().any(|&q| overlaps(p, q)))
    }
}
