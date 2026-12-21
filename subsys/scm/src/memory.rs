//! Physical memory assignment. linux: qcom_scm_assign_mem, __qcom_scm_assign_mem.
use crate::{
    Arg::{ReadOnly, Value},
    Error, Invalid, Request, Result, Scm, invoke,
    service::ASSIGN,
};
use hw::{BusAddr, DmaBuffer, Fence, Hal, Segment};
/// Host operating system.
pub const HLOS: u8 = 3;
/// Protected video elementary stream (linux: secure_buffer.h VMID_CP_BITSTREAM).
pub const CP_BITSTREAM: u8 = 9;
/// Protected video surfaces (VMID_CP_PIXEL).
pub const CP_PIXEL: u8 = 10;
/// Protected video working storage (VMID_CP_NON_PIXEL).
pub const CP_NON_PIXEL: u8 = 11;
/// Protected user interface (VMID_CP_SEC_DISPLAY).
pub const CP_SEC_DISPLAY: u8 = 0x11;
/// Protected viewfinder and rotation (VMID_CP_CAMERA_PREVIEW).
pub const CP_CAMERA_PREVIEW: u8 = 0x1d;
/// Modem subsystem.
pub const MSS_MSA: u8 = 15;
/// Navigation subsystem.
pub const NAV: u8 = 43;
/// Wireless subsystem.
pub const WLAN: u8 = 24;
/// Wireless copy engines.
pub const WLAN_CE: u8 = 25;
/// Read access.
pub const READ: u8 = 4;
/// Write access.
pub const WRITE: u8 = 2;
/// Execute access.
pub const EXEC: u8 = 1;
/// Read and write.
pub const RW: u8 = 6;
/// Read, write and execute.
pub const RWX: u8 = 7;
/// One physical memory region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    /// Base address.
    pub base: u64,
    /// Length in bytes.
    pub size: u64,
}

impl Region {
    /// End-exclusive region, excluding empty and overflowing extents.
    pub const fn end(self) -> Option<u64> {
        if self.size == 0 {
            None
        } else {
            self.base.checked_add(self.size)
        }
    }
    /// Test for overlap, treating malformed regions as conflicting.
    pub fn intersects(self, other: Self) -> bool {
        self.end()
            .zip(other.end())
            .is_none_or(|(a, b)| self.base < b && other.base < a)
    }
}
/// One destination VM permission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grant {
    /// VM number below 64.
    pub vmid: u8,
    /// Combined read, write and execute bits.
    pub permissions: u8,
}

impl Grant {
    /// Validate a single entry and return its ownership mask.
    pub const fn bit(self) -> Option<u64> {
        if self.permissions == 0 || self.permissions > RWX || self.vmid >= 64 {
            None
        } else {
            Some(1u64 << self.vmid)
        }
    }
}
const fn align(n: usize) -> Option<usize> {
    match n.checked_add(63) {
        Some(v) => Some(v & !63),
        None => None,
    }
}
/// Required size for a 64-byte-aligned assignment scratch buffer.
pub fn scratch_bytes(owners: u64, regions: usize, grants: usize) -> Option<usize> {
    if owners == 0 || regions == 0 || grants == 0 || grants > 64 || regions > u32::MAX as usize / 16
    {
        return None;
    }
    align(owners.count_ones() as usize * 4)?
        .checked_add(align(regions.checked_mul(16)?)?)?
        .checked_add(align(grants * 24)?)
}
/// Preflight an assignment without touching DMA or the monitor. Return
/// the number of scratch bytes and the resulting VM mask. Callers can
/// validate a complete batch plan before any individual transfer.
pub fn validate(
    d: &impl DmaBuffer,
    regions: &[Region],
    owners: u64,
    dest: &[Grant],
) -> Result<(usize, u64)> {
    let size =
        scratch_bytes(owners, regions.len(), dest.len()).ok_or(Error::Invalid(Invalid::Size))?;
    let scratch = Region {
        base: d.bus_addr().0,
        size: size as u64,
    };
    if d.len() < size || !d.bus_addr().is_aligned(64) || scratch.end().is_none() {
        return Err(Error::Invalid(Invalid::Scratch));
    }
    for (i, r) in regions.iter().enumerate() {
        if r.end().is_none() || regions[..i].iter().any(|a| r.intersects(*a)) {
            return Err(Error::Invalid(Invalid::Region));
        }
        if r.intersects(scratch) {
            return Err(Error::Invalid(Invalid::Scratch));
        }
    }
    Ok((size, owner_mask(dest)?))
}
/// Check a complete, nonempty grant list and return the owner mask.
/// Duplicate VMs are rejected, even if their permissions agree.
pub fn owner_mask(dest: &[Grant]) -> Result<u64> {
    if dest.is_empty() || dest.len() > 64 {
        return Err(Error::Invalid(Invalid::Owners));
    }
    let mut next = 0;
    for g in dest {
        let bit = g.bit().ok_or(Error::Invalid(Invalid::Owners))?;
        if next & bit != 0 {
            return Err(Error::Invalid(Invalid::Owners));
        }
        next |= bit;
    }
    Ok(next)
}
fn prepare(
    d: &mut impl DmaBuffer,
    regions: &[Region],
    owners: u64,
    dest: &[Grant],
    size: usize,
) -> Request {
    let src = d.bus_addr();
    let n = owners.count_ones() as usize * 4;
    let maps = n.next_multiple_of(64);
    let perms = maps + (regions.len() * 16).next_multiple_of(64);
    for i in (0..size).step_by(64) {
        d.write_bytes(i, &[0; 64]);
    }
    let mut ids = owners;
    for i in (0..n).step_by(4) {
        d.write_u32_le(i, ids.trailing_zeros());
        ids &= ids - 1;
    }
    for (i, r) in regions.iter().enumerate() {
        d.write_u64_le(maps + i * 16, r.base);
        d.write_u64_le(maps + i * 16 + 8, r.size);
    }
    for (i, g) in dest.iter().enumerate() {
        d.write_u32_le(perms + i * 24, u32::from(g.vmid));
        d.write_u32_le(perms + i * 24 + 4, u32::from(g.permissions));
    }
    Request::new(
        ASSIGN,
        [
            ReadOnly(BusAddr(src.0 + maps as u64)),
            Value(regions.len() as u64 * 16),
            ReadOnly(src),
            Value(n as u64),
            ReadOnly(BusAddr(src.0 + perms as u64)),
            Value(dest.len() as u64 * 24),
            Value(0),
        ],
    )
}
/// Transfer one or more disjoint physical extents with common ownership.
/// The caller quiesces DMA, enforces the platform's page granularity and
/// keeps the descriptor buffer accessible to the host. Change the local
/// ownership mask only after firmware accepts the operation.
pub async fn assign<S: Scm + ?Sized, H: Hal + ?Sized>(
    s: &mut S,
    h: &H,
    scratch: &mut impl DmaBuffer,
    regions: &[Region],
    owners: &mut u64,
    dest: &[Grant],
) -> Result<()> {
    let (size, next) = validate(scratch, regions, *owners, dest)?;
    let r = prepare(scratch, regions, *owners, dest, size);
    scratch.sync_for_device(0, size);
    h.fence(Fence::DmaWrite);
    invoke(s, h, &r).await?.check()?;
    h.fence(Fence::Full);
    *owners = next;
    Ok(())
}

/// Protected Venus IOVA range and its optional non-pixel subrange.
/// This service configures the processor address space independently
/// of physical VM assignments and page-table installation.
/// linux: qcom_scm-smc.c __qcom_scm_mem_protect_video,
/// hfi_common.c __protect_cp_mem.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Video {
    protected: Segment,
    nonpixel: Option<Segment>,
}

impl Video {
    /// Require nonempty, nonwrapping 32-bit windows. The protected
    /// aperture may start at address zero.
    pub fn new(protected: Segment, nonpixel: Option<Segment>) -> Result<Self> {
        let valid =
            |s: Segment| !s.is_empty() && u32::try_from(s.addr.0).is_ok() && s.end() <= 1u64 << 32;
        if !valid(protected)
            || nonpixel.is_some_and(|s| {
                !valid(s) || s.addr.0 < protected.addr.0 || s.end() > protected.end()
            })
        {
            return Err(Invalid::Region.into());
        }
        Ok(Self {
            protected,
            nonpixel,
        })
    }

    /// Full aperture followed by the non-pixel exception. These four
    /// integers are scalar IOVAs and sizes, never SCM buffer pointers.
    #[must_use]
    pub fn request(self) -> Request {
        let second = self.nonpixel.unwrap_or(Segment::new(BusAddr(0), 0));
        Request::new(
            crate::service::VIDEO_PROTECT,
            [
                Value(self.protected.addr.0),
                Value(u64::from(self.protected.len)),
                Value(second.addr.0),
                Value(u64::from(second.len)),
            ],
        )
    }

    /// Apply immediately after authenticated processor startup and
    /// before publishing the firmware queues. The service returns
    /// success in the transport status. W1 is not a second status code.
    pub async fn protect<S: Scm + ?Sized, H: Hal + ?Sized>(self, s: &mut S, h: &H) -> Result<()> {
        invoke(s, h, &self.request()).await.map(|_| ())
    }
}
