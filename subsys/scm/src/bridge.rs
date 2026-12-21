//! Shared-memory bridge descriptors for the SCM MP service.
//! linux: qtee_shmbridge_register and qcom_scm_shm_bridge_create.
use crate::{
    Arg::Value,
    Error, Invalid, Request, Result,
    memory::{HLOS, RW, RWX, Region},
    service::{BRIDGE_CREATE, BRIDGE_DELETE, BRIDGE_ENABLE},
};
/// Low address bits reserved for permissions and flags.
pub const PAGE: u64 = 4096;
/// Number of 16-bit VM identifiers in a register.
pub const MAX_VMS: usize = 4;
/// Firmware does not implement the bridge.
pub const NOT_SUPPORTED: u64 = 4;
/// One non-secure VM with standard read, write and execute permission bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// Firmware VM identifier.
    pub vmid: u16,
    /// Nonzero subset of [`RWX`].
    pub permissions: u8,
}
/// Access to a single contiguous physical region. Firmware receives
/// non-secure permissions and VM identifiers in matching list order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy<'a> {
    /// Up to four distinct non-secure VMs.
    pub access: &'a [Access],
    /// Secure world permissions.
    pub secure: u8,
    /// Set the self-owner flag and hypervisor RW access.
    pub hypervisor: bool,
}
impl Policy<'static> {
    /// Host OS and secure world share read-write access.
    pub const HOST: Self = Self {
        access: &[Access {
            vmid: HLOS as u16,
            permissions: RW,
        }],
        secure: RW,
        hypervisor: false,
    };
    /// Firmware identifies its non-secure owner through the hypervisor.
    pub const HYPERVISOR: Self = Self {
        access: &[],
        secure: RW,
        hypervisor: true,
    };
}
impl Policy<'_> {
    /// Build the four-register descriptor. On success a1 is zero and
    /// a2 is the full-width handle required by [`delete`].
    pub fn create(self, region: Region) -> Result<Request> {
        if region.end().is_none()
            || !region.base.is_multiple_of(PAGE)
            || !region.size.is_multiple_of(PAGE)
        {
            return Err(Error::Invalid(Invalid::Region));
        }
        if self.secure == 0
            || self.secure > RWX
            || self.access.len() > MAX_VMS
            || (self.access.is_empty() && !self.hypervisor)
        {
            return Err(Error::Invalid(Invalid::Owners));
        }
        let mut vms = 0u64;
        let mut perms = 0u64;
        for (i, a) in self.access.iter().enumerate() {
            if a.permissions == 0
                || a.permissions > RWX
                || self.access[..i].iter().any(|b| a.vmid == b.vmid)
            {
                return Err(Error::Invalid(Invalid::Owners));
            }
            vms = (vms << 16) | u64::from(a.vmid);
            perms = (perms << 3) | u64::from(a.permissions);
        }
        let owner = if self.hypervisor {
            (1 << 1) | (u64::from(RW) << 2)
        } else {
            0
        };
        Ok(Request::new(
            BRIDGE_CREATE,
            [
                Value(region.base | perms),
                Value(region.base | u64::from(self.secure)),
                Value(region.size | ((self.access.len() as u64) << 9) | owner),
                Value(vms),
            ],
        ))
    }
}
/// Enable the bridge mechanism. A nonzero a1 indicates failure.
pub const fn enable() -> Request {
    Request::new(BRIDGE_ENABLE, [])
}
/// Delete by firmware handle. The ABI reports only transport status.
pub const fn delete(handle: u64) -> Request {
    Request::new(BRIDGE_DELETE, [Value(handle)])
}
