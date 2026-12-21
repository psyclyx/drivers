//! linux: gxp-firmware.c firmware_get_cfg_resource_v2/v3,
//! gxp-vd.c map_cfg_regions, gxp-firmware-data.c set_system_cfg_region.
use super::{SHARED, SLICE};
use crate::{CORES, Invalid, Result, SLICES, Unsupported, error::resource};
use gcip::image::{Config, Flags, Region};
use gcip_runtime::{Access, Grant, Lease};
use hw::ByteSource;

/// Core logger progress reported by firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogStatus {
    /// Firmware-side state bits.
    pub state: u32,
    /// Published telemetry watermark.
    pub available: u32,
}
impl LogStatus {
    /// Decode a system descriptor telemetry entry.
    pub fn parse(bytes: &[u8; 8]) -> Self {
        Self {
            state: bytes.u32_at(0),
            available: bytes.u32_at(4),
        }
    }
}

/// Processor-visible addresses for one virtual device. The backing
/// slice is selected separately when a client is admitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shared {
    /// One merged MCU mapping in v3, separate core pages in v2.
    cores: Region,
    /// Separate virtual-device region in v2.
    context: Option<Region>,
    /// The system descriptor is shared across all clients.
    system: Region,
}
impl Shared {
    /// Device-visible core or combined mapping.
    pub const fn cores(self) -> Region {
        self.cores
    }
    /// Standalone virtual descriptor when using protocol 2.
    pub const fn context(self) -> Option<Region> {
        self.context
    }
    /// Split system mapping.
    pub const fn system(self) -> Region {
        self.system
    }
    /// Current location of the kernel's read-only descriptor in the
    /// 512 KiB pool. The following half is writable by the DSP.
    pub const fn offset(self) -> u32 {
        SHARED - self.system.bytes()
    }
    /// Offset within the pool of a firmware progress entry.
    pub fn logger(self, core: usize) -> Result<usize> {
        if core >= CORES {
            return Err(Invalid::Config.into());
        }
        Ok((self.offset() + self.system.bytes() / 2) as usize + core * 8)
    }
    /// Validate protocol versions, lengths, non-overlap and page splits.
    pub fn parse(cfg: &Config) -> Result<Self> {
        if cfg.protocol() < 2 {
            return Err(Unsupported::Protocol.into());
        }
        let region = |i| -> Result<Region> {
            let mapping = cfg.fixed(i).map_err(Invalid::Data)?;
            let r = mapping.device;
            if mapping.flags.contains(Flags::MMIO) || !r.paged() || r.end() > 1 << 32 {
                return Err(Invalid::Memory.into());
            }
            Ok(r)
        };
        let (cores, context, system) = if cfg.protocol() == 2 {
            (region(0)?, Some(region(1)?), region(2)?)
        } else {
            (
                region(0)?.sub(0, SLICE).map_err(Invalid::Data)?,
                None,
                region(1)?,
            )
        };
        Self::checked(cores, context, system)
    }
    pub(crate) fn checked(cores: Region, context: Option<Region>, system: Region) -> Result<Self> {
        if cores.bytes() > SLICE
            || cores.overlaps(system)
            || system.bytes() > SLICE
            || !system.bytes().is_multiple_of(8192)
            || context.is_some_and(|r| {
                r.bytes() > SLICE - cores.bytes() || r.overlaps(cores) || r.overlaps(system)
            })
        {
            return Err(Invalid::Memory.into());
        }
        Ok(Self {
            cores,
            context,
            system,
        })
    }
    /// Populate the read-only system descriptor. The hardware ABI has
    /// four loggers and four tracers even on a three-core device.
    pub fn descriptor(logs: &[Option<Grant>; CORES], dump: Option<Grant>) -> Result<[u8; 100]> {
        let mut data = [0; 100];
        let pointer = |grant: Grant| -> Result<u32> {
            if grant.access() != Access::ReadWrite
                || grant.device() + u64::from(grant.bytes()) > 1 << 32
            {
                return Err(Invalid::Memory.into());
            }
            Ok(grant.device() as u32)
        };
        if let Some(g) = dump {
            data[..4].copy_from_slice(&pointer(g)?.to_le_bytes());
        }
        for (i, log) in logs.iter().enumerate() {
            if let Some(g) = *log {
                let start = 4 + i * 12;
                data[start] = 1;
                data[start + 4..start + 8].copy_from_slice(&pointer(g)?.to_le_bytes());
                data[start + 8..start + 12].copy_from_slice(&g.bytes().to_le_bytes());
            }
        }
        Ok(data)
    }
    /// Bind one distinct slice and the two system halves with minimum
    /// permissions. The caller supplies the exact physical pool.
    pub fn map<const N: usize>(self, lease: &mut Lease<N>, pool: Region, slice: u8) -> Result<()> {
        if usize::from(slice) >= SLICES || pool.bytes() != SHARED {
            return Err(Invalid::Memory.into());
        }
        let base = u32::from(slice) * SLICE;
        let mut install = |r: Region, offset: u32, access: Access| {
            let pa = pool.sub(offset, r.bytes()).map_err(Invalid::Data)?;
            lease
                .add(Grant::new(r.start(), pa.start(), r.bytes(), access).map_err(resource)?)
                .map_err(resource)
        };
        install(self.cores, base, Access::ReadWrite)?;
        if let Some(r) = self.context {
            install(r, base + self.cores.bytes(), Access::ReadWrite)?;
        }
        let half = self.system.bytes() / 2;
        install(
            self.system.sub(0, half).map_err(Invalid::Data)?,
            self.offset(),
            Access::Read,
        )?;
        install(
            self.system.sub(half, half).map_err(Invalid::Data)?,
            self.offset() + half,
            Access::ReadWrite,
        )
    }
}
