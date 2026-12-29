//! Rio protected image geometry and external mailbox grants.
//!
//! linux: edgetpu-firmware.c edgetpu_firmware_setup_image,
//! edgetpu_firmware_update_remapped_data_region and
//! edgetpu-telemetry.c set_telemetry_mem.
use crate::{CORES, Invalid, Result, Unsupported, error::resource};
use gcip::image::{Config, Region, Telemetry};
use gcip_runtime::{Access, Grant};
use hw::{BusAddr, Segment};
mod peer;
pub use peer::{Attachment, PeerProfile, Queue};

/// Default remap split for older firmware images.
pub const DEFAULT_LIMIT: u32 = 1 << 20;
/// Legacy firmware places one log and one trace ring per core.
pub const DEFAULT_TELEMETRY: Telemetry = Telemetry {
    count: CORES as u8,
    log: 16 * 4096,
    trace: 64 * 4096,
};
/// All local state machines in rio/config-csrs.h.
pub const PSMS: usize = 4;
/// A valid local power state is already selected.
pub const VALID: u32 = 1 << 4;
/// Automatic state selection is ready.
pub const DONE: u32 = 1 << 7;
/// The low-power controller has completed shutdown.
pub const GATED: u32 = 1 << 8;
/// The core gating state and automatic control source.
pub const CORE_POLICY: u32 = (4 << 3) | (1 << 6);
/// Inner-shareable reads and writes.
pub const INNER: u32 = (1 << 13) | (1 << 12) | 1;
/// Cluster selection mask of a standard VII packet.
pub const CLUSTERS: u8 = 0b111;

/// Verify the local sequencer is at rest.
#[inline]
pub const fn stopped(word: u32) -> bool {
    word == 0 || word & GATED != 0
}

/// Per-image memory plan derived before loading. The caller independently
/// grants every range and the processor's instruction-remap origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    code: Region,
    shared: Grant,
    secure: Option<Region>,
    telemetry: Telemetry,
    pool: Region,
}
pub(crate) fn region(start: u64, bytes: u32) -> Result<Region> {
    Region::new(start, bytes).map_err(|_| Invalid::Memory.into())
}
impl Layout {
    /// Determine physical reservations and device addresses from the header.
    pub fn parse(cfg: &Config, instruction: u64) -> Result<Self> {
        if !cfg.privilege().protected() || cfg.sanitizer().0 != 0 {
            return Err(Unsupported::Firmware.into());
        }
        let code = cfg.code().map_err(Invalid::Data)?;
        let shared = cfg.shared().map_err(Invalid::Data)?;
        let secure = cfg.secure().map_err(Invalid::Data)?;
        let telemetry = cfg.telemetry().unwrap_or(DEFAULT_TELEMETRY);
        let layout = Self::checked(
            instruction,
            code,
            shared,
            secure,
            cfg.shared_iova(),
            telemetry,
        )?;
        if cfg.carveout() < layout.code.start() || cfg.carveout() >= layout.code.end() {
            return Err(Invalid::Memory.into());
        }
        Ok(layout)
    }
    pub(crate) fn checked(
        instruction: u64,
        request: Region,
        data: Option<Region>,
        secure: Option<Region>,
        iova: u32,
        telemetry: Telemetry,
    ) -> Result<Self> {
        let shared = match data {
            Some(r) => r,
            None => region(request.start() + u64::from(DEFAULT_LIMIT), DEFAULT_LIMIT)?,
        };
        let (code, device) =
            Self::place(instruction, request, shared, iova).ok_or(Invalid::Memory)?;
        if secure.is_some_and(|s| {
            s.overlaps(shared) || s.overlaps(code) || data.is_none() && shared.end() > s.start()
        }) {
            return Err(Invalid::Memory.into());
        }
        let grant = Grant::new(
            device.start(),
            shared.start(),
            shared.bytes(),
            Access::ReadWrite,
        )
        .map_err(resource)?;
        if !(1..=CORES as u8).contains(&telemetry.count)
            || gcip::telemetry::header(telemetry.log).is_err()
            || gcip::telemetry::header(telemetry.trace).is_err()
        {
            return Err(Unsupported::Protocol.into());
        }
        let prefix = u32::try_from(telemetry.bytes()).map_err(|_| Invalid::Memory)?;
        let available = shared.bytes().checked_sub(prefix).ok_or(Invalid::Memory)?;
        let pool = device.sub(prefix, available).map_err(Invalid::Data)?;
        Ok(Self {
            code,
            shared: grant,
            secure,
            telemetry,
            pool,
        })
    }
    // The memory from the code up to the shared data, and the device's view of
    // the latter. `None` if they do not fit each other or its address space.
    fn place(
        instruction: u64,
        request: Region,
        shared: Region,
        iova: u32,
    ) -> Option<(Region, Region)> {
        let start = request.start();
        let length = u32::try_from(shared.start().checked_sub(start)?).ok()?;
        let code = Region::new(start, length).ok()?;
        let mapped = Region::new(instruction, length).ok()?;
        let at = if iova == 0 {
            mapped.end()
        } else {
            u64::from(iova)
        };
        let device = Region::new(at, shared.bytes()).ok()?;
        let fits = code.contains(request)
            && code.paged()
            && mapped.paged()
            && instruction != 0
            && mapped.end() <= 1 << 32
            && device.end() <= 1 << 32
            && device.start() >= instruction + u64::from(request.bytes());
        fits.then_some((code, device))
    }
    /// Physical code and internal-data reservation.
    pub const fn code(self) -> Region {
        self.code
    }
    /// Approved CPU and processor address pair for the remapped data.
    pub const fn shared(self) -> Grant {
        self.shared
    }
    /// Additional protected data region, if present.
    pub const fn secure(self) -> Option<Region> {
        self.secure
    }
    /// Logging and tracing geometry from the image.
    pub const fn telemetry(self) -> Telemetry {
        self.telemetry
    }
    /// Region available for KCI, VII and external queues after telemetry.
    pub const fn pool(self) -> Region {
        self.pool
    }
    /// Exact per-instance log and trace extents in firmware order.
    pub fn rings(self, instance: usize) -> Result<[Segment; 2]> {
        let t = self.telemetry;
        if instance >= usize::from(t.count) {
            return Err(Invalid::Config.into());
        }
        let start =
            self.shared.device() + instance as u64 * (u64::from(t.log) + u64::from(t.trace));
        Ok([
            Segment::new(BusAddr(start), t.log),
            Segment::new(BusAddr(start + u64::from(t.log)), t.trace),
        ])
    }
    /// Detect physical aliases across all protection domains.
    pub fn reserved(self, grant: Grant) -> bool {
        grant.overlaps(self.code)
            || grant.aliases(self.shared)
            || self.secure.is_some_and(|s| grant.overlaps(s))
    }
    /// Physical counterpart of a queue allocation within the remap pool.
    pub fn physical(self, device: Region) -> Result<Region> {
        if !self.pool.contains(device) {
            return Err(Invalid::Memory.into());
        }
        region(
            self.shared.physical() + (device.start() - self.shared.device()),
            device.bytes(),
        )
    }
}

/// Rio silicon operating points in kHz, from rio/config-pwr-state.h.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Rate {
    /// 226 MHz.
    Minimum = 226_000,
    /// 455 MHz.
    UltraLow = 455_000,
    /// 627 MHz.
    VeryLow = 627_000,
    /// 712 MHz.
    SubLow = 712_000,
    /// 845 MHz.
    Low = 845_000,
    /// 1066 MHz.
    Medium = 1_066_000,
    /// 1119 MHz.
    Nominal = 1_119_000,
}
impl Rate {
    /// Decode the PLL_CON3 multiplier as in edgetpu_soc_pm_get_rate.
    /// Call only for the Rio clock controller.
    pub const fn decode(word: u32) -> Option<Self> {
        Some(match (word >> 16) & 0x3ff {
            221 => Self::Minimum,
            222 => Self::UltraLow,
            153 => Self::VeryLow,
            174 => Self::SubLow,
            206 => Self::Low,
            130 => Self::Medium,
            182 => Self::Nominal,
            _ => return None,
        })
    }
}
