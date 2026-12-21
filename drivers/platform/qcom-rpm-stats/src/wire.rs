//! Firmware layouts. linux: struct stats_entry and
//! struct msm_rpm_master_stats.
use crate::{Invalid, Result};
use hw::{BusAddr, ByteSource};
use rpmh_stats::Record;
/// SoC sleep memory format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Two records with appended votes at resource start.
    Legacy,
    /// Two records with appended votes through the RPM offset.
    Rpm,
    /// Three records without votes through the RPMh offset.
    Rpmh,
}

impl Layout {
    /// Number of firmware records.
    pub const fn count(self) -> usize {
        match self {
            Self::Rpmh => 3,
            _ => 2,
        }
    }
    /// Record length including any appended voting fields.
    pub const fn stride(self) -> usize {
        match self {
            Self::Rpmh => 32,
            _ => 48,
        }
    }
    /// Region to map for the entries.
    pub const fn bytes(self) -> usize {
        self.count() * self.stride()
    }
    /// Reproduce the firmware address composition. Validate the address
    /// against platform resources before mapping it.
    pub const fn address(self, base: BusAddr, offset: u32) -> Option<BusAddr> {
        let addr = match self {
            Self::Legacy => base.0,
            _ => base.0 | offset as u64,
        };
        if addr & 3 != 0 || addr.checked_add(self.bytes() as u64 - 1).is_none() {
            None
        } else {
            Some(BusAddr(addr))
        }
    }
    /// Decode a single sleep record at the start of a buffer.
    pub fn decode(self, data: &[u8]) -> Option<SleepRecord> {
        if data.len() < self.stride() {
            return None;
        }
        let counters = Record::parse(data)?;
        let votes = if self == Self::Rpmh {
            None
        } else {
            Some(data.u32_at(32))
        };
        Some(SleepRecord { counters, votes })
    }
}
/// One SoC sleep mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SleepRecord {
    /// Residency record with a four-byte type tag in the version field.
    pub counters: Record,
    /// Active client votes for appended formats.
    pub votes: Option<u32>,
}

impl SleepRecord {
    /// Little-endian stat_type, including spaces or trailing zeroes.
    pub const fn kind(self) -> [u8; 4] {
        self.counters.version.to_le_bytes()
    }
}
/// Master statistics layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// Shutdown count and active core mask.
    V1,
    /// Active core mask, shutdown count, transition timestamps and XO residency.
    V2,
}

impl Version {
    /// Required bytes in one master slot.
    pub const fn bytes(self) -> usize {
        match self {
            Self::V1 => 8,
            Self::V2 => 80,
        }
    }
    /// Read an unaligned copy without assuming Rust or C layout.
    pub fn decode(self, data: &[u8]) -> Option<Master> {
        if data.len() < self.bytes() {
            return None;
        }
        let a = data.u32_at(0);
        let b = data.u32_at(4);
        if self == Self::V1 {
            return Some(Master {
                shutdowns: a,
                active: b,
                detail: None,
            });
        }
        let detail = Detail {
            shutdown_request: data.u64_at(8),
            wakeup: data.u64_at(16),
            bringup_request: data.u64_at(24),
            bringup_ack: data.u64_at(32),
            reason: data.u32_at(40),
            sleep_ticks: data.u32_at(44),
            wake_ticks: data.u32_at(48),
            xo: Record {
                version: 2,
                count: data.u32_at(52),
                last_entered: data.u64_at(56),
                last_exited: data.u64_at(64),
                accumulated: data.u64_at(72),
            },
        };
        Some(Master {
            active: a,
            shutdowns: b,
            detail: Some(detail),
        })
    }
}
/// RPM status for one resource master.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Master {
    /// Active core mask.
    pub active: u32,
    /// Shutdown count.
    pub shutdowns: u32,
    /// Additional fields in v2.
    pub detail: Option<Detail>,
}

/// Master handshake timestamps and clock residency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detail {
    /// Shutdown request ticks.
    pub shutdown_request: u64,
    /// Wake indication ticks.
    pub wakeup: u64,
    /// Bringup request ticks.
    pub bringup_request: u64,
    /// Bringup acknowledgement ticks.
    pub bringup_ack: u64,
    /// Wake reason, zero for unscheduled and one for scheduled.
    pub reason: u32,
    /// Most recent sleep transition duration.
    pub sleep_ticks: u32,
    /// Most recent wake transition duration.
    pub wake_ticks: u32,
    /// Crystal oscillator residency.
    pub xo: Record,
}

/// Message RAM geometry supplied by firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MasterConfig {
    /// Record format.
    pub version: Version,
    /// Number of masters.
    pub count: usize,
    /// Slot stride.
    pub stride: usize,
    /// Mapped length in bytes.
    pub span: usize,
}

impl MasterConfig {
    /// Validate a master index against the mapping before access.
    pub fn offset(self, index: usize) -> Result<usize> {
        let size = self.version.bytes();
        if index >= self.count {
            return Err(Invalid::Index(index).into());
        }
        if self.stride & 3 != 0 || self.stride < size {
            return Err(Invalid::Mapping.into());
        }
        let off = index.checked_mul(self.stride).ok_or(Invalid::Mapping)?;
        if off.checked_add(size).is_none_or(|end| end > self.span) {
            return Err(Invalid::Mapping.into());
        }
        Ok(off)
    }
}
