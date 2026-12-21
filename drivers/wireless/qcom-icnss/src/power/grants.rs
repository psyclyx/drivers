//! Tracked secure-firmware transitions for the modem shared area.
use crate::{Msa, Permissions};
use qmi::wlfw::{MAX_REGIONS, Region};

/// Maximum assignment descriptor storage for a single region. One
/// cache line for source owners, one for the region and two for the
/// three possible destination grants.
pub const ASSIGNMENT_BYTES: usize = 256;

/// Apply a [`super::Resource::Assignment`] through the secure channel. Use only
/// for grants owned by the current controller epoch. The caller isolates
/// the peer before release. The scratch mapping must be physically
/// addressed, 64-byte aligned and disjoint from the entire MSA.
///
/// linux: ath10k_qmi_map_msa_permission and ath10k_qmi_unmap_msa_permission.
pub async fn assign_region(
    monitor: &mut (impl scm::Scm + ?Sized),
    h: &(impl hw::Hal + ?Sized),
    scratch: &mut impl hw::DmaBuffer,
    msa: Msa,
    region: Region,
    share: bool,
) -> scm::Result<()> {
    use scm::memory::{self, Grant, HLOS, MSS_MSA, RW, WLAN, WLAN_CE};
    if msa.permissions == Permissions::Fixed || !msa.contains(region) {
        return Err(scm::Invalid::Region.into());
    }
    let base = scratch.bus_addr().0;
    let end = base
        .checked_add(scratch.len() as u64)
        .ok_or(scm::Invalid::Scratch)?;
    if scratch.len() < ASSIGNMENT_BYTES || (base < msa.base + u64::from(msa.size) && end > msa.base)
    {
        return Err(scm::Invalid::Scratch.into());
    }
    let regions = [memory::Region {
        base: region.address,
        size: u64::from(region.size),
    }];
    let remote = [
        Grant {
            vmid: MSS_MSA,
            permissions: RW,
        },
        Grant {
            vmid: WLAN,
            permissions: RW,
        },
        Grant {
            vmid: WLAN_CE,
            permissions: RW,
        },
    ];
    let remote = &remote[..if region.secure { 2 } else { 3 }];
    let host = [Grant {
        vmid: HLOS,
        permissions: RW,
    }];
    let (src, dest) = if share {
        (host.as_slice(), remote)
    } else {
        (remote, host.as_slice())
    };
    let mut owners = src.iter().fold(0u64, |set, g| set | (1u64 << g.vmid));
    memory::assign(monitor, h, scratch, &regions, &mut owners, dest).await
}

/// Persistent ownership records for one host-owned MSA allocation.
///
/// Start with exclusive host ownership. Retain this object until all
/// grants have been returned after remote isolation. The monitor must
/// report success without suspension after a change takes effect, as in
/// the synchronous Qualcomm SCM transfer with retries on busy. Recover
/// an interrupted monitor before resuming here. A higher-level callback
/// can be cancelled before or after the operation without duplicating a
/// transfer when the controller reconciles the grant.
pub struct Grants {
    msa: Msa,
    active: [Option<Region>; MAX_REGIONS as usize],
}

impl Grants {
    /// Bind an explicit assignment plan. Fixed ownership requires no
    /// SCM operations and cannot be tracked as dynamic grants.
    pub fn new(msa: Msa) -> scm::Result<Self> {
        if !msa.valid() || msa.permissions == Permissions::Fixed {
            return Err(scm::Invalid::Region.into());
        }
        Ok(Self {
            msa,
            active: [None; MAX_REGIONS as usize],
        })
    }
    /// Confirmed regions presently accessible to the remote endpoint.
    pub fn active(&self) -> impl Iterator<Item = Region> + '_ {
        self.active.iter().flatten().copied()
    }

    fn slot(&self, region: Region, share: bool) -> scm::Result<Option<usize>> {
        if !self.msa.contains(region) {
            return Err(scm::Invalid::Region.into());
        }
        for (i, &slot) in self.active.iter().enumerate() {
            let Some(existing) = slot else { continue };
            if existing == region {
                return Ok((!share).then_some(i));
            }
            if Msa::overlap(existing, region) {
                return Err(scm::Invalid::Region.into());
            }
        }
        if !share {
            return Ok(None);
        }
        let free = self
            .active
            .iter()
            .position(Option::is_none)
            .ok_or(scm::Invalid::Region)?;
        Ok(Some(free))
    }

    /// Establish or withdraw one [`super::Resource::Assignment`]. Repeat
    /// requests use the last confirmed ownership. Conflicting and
    /// overlapping requests fail before calling firmware.
    pub async fn change(
        &mut self,
        monitor: &mut (impl scm::Scm + ?Sized),
        h: &(impl hw::Hal + ?Sized),
        scratch: &mut impl hw::DmaBuffer,
        region: Region,
        share: bool,
    ) -> scm::Result<()> {
        if let Some(slot) = self.slot(region, share)? {
            assign_region(monitor, h, scratch, self.msa, region, share).await?;
            self.active[slot] = share.then_some(region);
        }
        Ok(())
    }
}
