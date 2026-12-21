//! EL3 log ABI. linux: exynos-seclog.h, exynos-seclog.c and exynos-smc.h.
use crate::{Fault, Invalid, Result, Unsupported};
use hw::BusAddr;
use smccc::{Function, Registers};

/// SMC_CMD_SEC_LOG_INFO.
pub const SEC_LOG_INFO: Function = Function::parse(0x8200_0610).unwrap();
/// Number of sec_log_info structures.
pub const CPUS: usize = 8;
/// SECLOG_LOG_BUF_SIZE, including the counter header.
pub const SLOT: usize = 0x1_0000;
/// Bytes required by the monitor.
pub const BYTES: usize = SLOT * CPUS;
/// SEC_PRINT_BUFFER_SIZE.
pub const LIMIT: usize = 128;
/// Number of per-loader status fields.
pub const LOADERS: usize = 7;

/// Producer count in sec_log_info.
pub const WRITE: usize = 0;
/// Consumer count.
pub const READ: usize = 4;
/// Counter at which the consumer must return to INITIAL.
pub const RETURN: usize = 8;
/// Physical address of the first log record in a batch.
pub const START: usize = 16;
/// Physical address after wrap.
pub const INITIAL: usize = 24;
/// End of sec_log_info, including ABI padding.
pub const INFO: usize = 32;
/// Size of log_header_info.
pub const HEADER: usize = 12;

/// Check the address before packing W1. The last byte must fit as well.
pub fn frame(base: BusAddr, bytes: usize, hwirq: u32) -> Result<Registers> {
    if bytes != BYTES {
        return Err(Invalid::Size.into());
    }
    if base.0 == 0 || base.0 & 4095 != 0 || base.0 > (1u64 << 32) - BYTES as u64 {
        return Err(Invalid::Address.into());
    }
    if hwirq == 0 {
        return Err(Invalid::Interrupt.into());
    }
    Ok(SEC_LOG_INFO.frame([base.0, bytes as u64, u64::from(hwirq), 0, 0, 0, 0]))
}
/// One LDFW status field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Loader {
    /// No error reported.
    Ready,
    /// Already initialized.
    Initialized,
    /// Call from the non-secure world.
    NonSecure,
    /// Unrecognized loader error value.
    BadStatus,
    /// Monitor logging unavailable.
    Unsupported,
    /// Unknown nibble.
    Other(u8),
}

/// Successful registration with optional loader-specific diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report(u32);
impl Report {
    /// W0 contains the result. SMCCC leaves the upper half unspecified.
    pub fn parse(x0: u64) -> Result<Self> {
        let raw = x0 as u32;
        match raw {
            0 => Ok(Self(0)),
            v if v >> 28 == 0xa => Ok(Self(v)),
            0xffff_ffff => Err(Fault::Size.into()),
            0xffff_fffe => Err(Fault::Address.into()),
            0xffff_fffd => Err(Fault::Interrupt.into()),
            0xffff_fffc => Err(Fault::Duplicate.into()),
            v if v == SEC_LOG_INFO.raw() => Err(Unsupported::Service.into()),
            _ => Err(Fault::Status(raw).into()),
        }
    }
    /// True when firmware supplied the seven LDFW nibbles.
    pub const fn has_diagnostics(self) -> bool {
        self.0 != 0
    }
    /// Status for loader 0 through 6. A plain success has all fields clear.
    pub const fn loader(self, index: u8) -> Option<Loader> {
        if index as usize >= LOADERS {
            return None;
        }
        Some(match ((self.0 >> (index * 4)) & 15) as u8 {
            0 => Loader::Ready,
            1 => Loader::Initialized,
            2 => Loader::NonSecure,
            14 => Loader::BadStatus,
            15 => Loader::Unsupported,
            v => Loader::Other(v),
        })
    }
}

/// One log_header_info followed by exactly `len` bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Message length without alignment padding.
    pub len: usize,
    /// Firmware seconds.
    pub seconds: u32,
    /// Firmware microseconds.
    pub micros: u32,
}

/// Validate the producer and wrap counters, including overflow at 2^32.
pub(crate) fn pending(read: u32, write: u32, wrap: u32) -> Result<u32> {
    let n = write.wrapping_sub(read);
    if n > ((SLOT - INFO) / HEADER) as u32 || (wrap != 0 && wrap.wrapping_sub(read) > n) {
        return Err(Fault::Counts.into());
    }
    Ok(n)
}
/// Convert an absolute firmware address to a checked slot-relative offset.
/// The producer reserves at least one byte at the end of the region.
pub(crate) fn offset(slot: u64, address: u64) -> Result<usize> {
    let rel = address.checked_sub(slot).ok_or(Fault::Position)?;
    if !(INFO as u64..(SLOT - HEADER) as u64).contains(&rel) || rel & 3 != 0 {
        return Err(Fault::Position.into());
    }
    Ok(rel as usize)
}
/// Check an entire record and advance over four-byte alignment padding.
pub(crate) fn advance(position: usize, length: u32) -> Result<usize> {
    if length > LIMIT as u32 || position >= SLOT - HEADER - length as usize {
        return Err(Fault::Length(length).into());
    }
    Ok((position + HEADER + length as usize + 3) & !3)
}
