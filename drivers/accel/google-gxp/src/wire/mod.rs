//! Callisto processor-local memory topology and register fields.
pub(crate) mod section;
pub use section::{Section, sections};
mod shared;
use crate::{Invalid, Result};
use gcip::image::Region;
pub use shared::{LogStatus, Shared};

/// Bytes reserved for each core image.
pub const CORE_BYTES: u32 = 1 << 20;
/// Start of the host-managed MCU data pool within the secure remap.
pub const DATA_OFFSET: u32 = 2 << 20;
/// Start of the boot control page.
pub const BOOT_OFFSET: u32 = (4 << 20) - 4096;
/// Total remapped MCU memory including code and protected data.
pub const REMAP: u32 = 4 << 20;
/// Total MCU shared configuration pool.
pub const SHARED: u32 = 512 << 10;
/// Bytes per virtual device.
pub const SLICE: u32 = 32 << 10;
/// Dedicated management PSM.
pub const MCU: usize = 3;
/// Block PSM.
pub const TOP: usize = 4;
/// Byte stride between power managers.
pub const STRIDE: usize = 0x1000;
/// PSM status indicates initialization completed.
pub const DONE: u32 = 1 << 7;
/// PSM status contains a valid state.
pub const VALID: u32 = 1 << 4;
/// Override both reset outputs.
pub const RESET: u32 = 3 << 15;
/// Drive a power transition request.
pub const REQUEST: u32 = 1 << 3;
/// Force the active power level.
pub const LEVEL: u32 = 1 << 2;
/// Processor accepts a power request.
pub const ACCEPT: u32 = 1 << 2;
/// Processor denies a power request.
pub const DENY: u32 = 1 << 3;
/// Watchdog control access key.
pub const KEY: u32 = 0xa55a_a55a;
/// Enable bit and interrupt-clear bit for the watchdog.
pub const WATCHDOG_ENABLE: u32 = 1;
/// Deassert a watchdog interrupt.
pub const WATCHDOG_CLEAR: u32 = 1 << 5;
/// Inner-shareable reads and writes on both fabric ports.
pub const INNER: u32 = (1 << 13) | (1 << 12) | 1;

/// Power sequencer state in the low four status bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Level {
    /// Powered.
    Active = 0,
    /// Clock gated.
    ClockGated = 1,
    /// Power gated with retention.
    Retention = 2,
    /// Power gated.
    Off = 3,
}
impl Level {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Active,
            1 => Self::ClockGated,
            2 => Self::Retention,
            3 => Self::Off,
            _ => return None,
        })
    }
}

impl Level {
    /// A stale state field has no meaning before the valid indication.
    pub const fn decode(status: u32) -> Option<Self> {
        if status & VALID != 0 {
            Self::from_raw(status & 15)
        } else {
            None
        }
    }
    /// Software transition target, with manual control selected.
    pub const fn command(self) -> u32 {
        1 | ((self as u32) << 2)
    }
}
/// MCU manager boot mode and optional DMA dump descriptor.
/// linux: gxp-mcu.c, gxp-mcu.h struct gxp_mcu_dump_config.
pub fn boot(recovery: bool, dump: Option<Region>) -> Result<[u8; 20]> {
    let mut data = [0; 20];
    data[0] = u8::from(recovery);
    if let Some(r) = dump {
        if r.end() > 1 << 32 {
            return Err(Invalid::Memory.into());
        }
        data[4..8].copy_from_slice(&(r.start() as u32).to_le_bytes());
        data[8..12].copy_from_slice(&r.bytes().to_le_bytes());
    }
    Ok(data)
}
