//! Firmware profile and QSEE_LOG service requests.
//! linux: tzdbg_get_tz_version and qcom_scm-smc.c.
use crate::{Fault, Result, error::service};
use hw::Hal;
use scm::{Command, Request, Scm, invoke};

/// Register an application log region with the trusted OS.
pub const REGISTER: Command = Command::new(50, 1, 6).unwrap();
/// Query the enforced log protection policy.
pub const PROTECTION: Command = Command::new(50, 1, 11).unwrap();
/// Ask firmware for a sealed export.
pub const EXPORT: Command = Command::new(50, 1, 12).unwrap();

/// Firmware ABI and protection as reported by SCM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Features {
    /// QSEE feature version.
    pub version: u32,
    /// Log feature revision.
    pub diag: u32,
    /// Set when the trusted OS allows only opaque exports.
    pub sealed: bool,
}
impl Features {
    /// Query QSEE layout, diagnostic layout and encryption policy.
    /// Failure of the last query never enables direct TZ log access.
    pub async fn query(s: &mut (impl Scm + ?Sized), h: &(impl Hal + ?Sized)) -> Result<Self> {
        let version = invoke(s, h, &scm::service::feature(10))
            .await
            .map_err(service)?
            .0[0];
        let diag = invoke(s, h, &scm::service::feature(6))
            .await
            .map_err(service)?
            .0[0];
        let policy = invoke(s, h, &Request::new(PROTECTION, []))
            .await
            .map_err(service)?
            .0[0];
        let sealed = match policy {
            0 => false,
            1 => true,
            v => return Err(Fault::Policy(v).into()),
        };
        Ok(Self {
            version: u32::try_from(version).map_err(|_| Fault::Layout)?,
            diag: u32::try_from(diag).map_err(|_| Fault::Layout)?,
            sealed,
        })
    }
    /// V9.2 through V9.4 have 32-bit positions and a larger log buffer.
    pub const fn wide(self) -> bool {
        self.diag >> 22 == 9 && matches!((self.diag >> 12) & 0x3ff, 2..=4)
    }
    /// Linux default QSEE application buffer size.
    pub const fn application_bytes(self) -> usize {
        if self.wide() { 128 * 1024 } else { 32 * 1024 }
    }
    /// Producer cursor format on TZ and application logs.
    pub const fn width(self) -> crate::Width {
        if self.wide() {
            crate::Width::Long
        } else {
            crate::Width::Short
        }
    }
    pub(crate) const fn boot_stride(self) -> usize {
        if self.version >= 0x80_0000 { 40 } else { 24 }
    }
    pub(crate) const fn irq_stride(self) -> usize {
        if self.version >= 0x100_0000 { 56 } else { 88 }
    }
}
