//! Translation windows, negotiated links and MSI geometry.
//! linux: `pcie-exynos-rc.h`, `pcie-exynos-common.h` and
//! `pcie-designware.h`.
use crate::{Invalid, Result};
use hw::{BusAddr, MsiMsg};

/// DesignWare unrolled iATU base relative to DBI.
pub const ATU_BASE: usize = 0x30_0000;
/// Address space per direction and index.
pub const ATU_SIZE: usize = 0x100;
/// Maximum number of iATU windows in either direction managed per port.
pub const REGIONS: usize = 8;
/// Maximum number of integrated MSI banks.
pub const BANKS: usize = 8;
/// Bytes between adjacent MSI banks.
pub const MSI_STRIDE: usize = 12;
/// Physical PHY configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// Gen3 x1 with one lane.
    Single,
    /// Gen3 x2 capable of training x1.
    Dual,
}
impl Port {
    /// Number of physical lanes, independent of negotiated width.
    #[must_use]
    pub const fn lanes(self) -> u8 {
        match self {
            Self::Single => 1,
            Self::Dual => 2,
        }
    }
    /// Exynos vendor and root-port device ID word.
    #[must_use]
    pub const fn id(self) -> u32 {
        match self {
            Self::Dual => 0xecec_144d,
            Self::Single => 0xeced_144d,
        }
    }
}
/// Optional interoperability settings selected by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Profile {
    /// Standard PCIe settings.
    Generic,
    /// Samsung modem endpoint with DesignWare port logic.
    Modem,
    /// Broadcom PCIe wireless endpoint.
    Broadcom,
    /// Qualcomm PCIe wireless endpoint.
    Qualcomm,
    /// Samsung PCIe wireless endpoint requiring continuous XO.
    Samsung,
}
/// A contiguous local aperture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Aperture {
    /// First byte.
    pub base: u64,
    /// Length in bytes.
    pub size: u64,
}
impl Aperture {
    /// Inclusive last byte, rejecting empty or overflowing ranges.
    #[must_use]
    pub const fn end(self) -> Option<u64> {
        if self.size == 0 {
            None
        } else {
            self.base.checked_add(self.size - 1)
        }
    }
    /// Complete coverage of a non-empty interval.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        match (self.end(), other.end()) {
            (Some(end), Some(last)) => self.base <= other.base && last <= end,
            _ => false,
        }
    }
    /// At least one byte shared between two valid apertures.
    #[must_use]
    pub const fn overlaps(self, other: Self) -> bool {
        match (self.end(), other.end()) {
            (Some(end), Some(last)) => self.base <= last && other.base <= end,
            _ => false,
        }
    }
}
/// One unrolled iATU address range, in the direction of the transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Start before translation. CPU physical address outbound, PCI address inbound.
    pub base: u64,
    /// Start after translation.
    pub target: u64,
    /// Length in bytes.
    pub size: u64,
}
impl Region {
    /// Range before translation.
    #[must_use]
    pub const fn source(self) -> Aperture {
        Aperture {
            base: self.base,
            size: self.size,
        }
    }
    /// Range after translation.
    #[must_use]
    pub const fn destination(self) -> Aperture {
        Aperture {
            base: self.target,
            size: self.size,
        }
    }
    /// Reverse the mapping for resource lookup.
    #[must_use]
    pub const fn inverse(self) -> Self {
        Self {
            base: self.target,
            target: self.base,
            size: self.size,
        }
    }
    /// Validate the hardware granularity and both inclusive limits.
    #[must_use]
    pub const fn valid(self, alignment: u32) -> bool {
        alignment.is_power_of_two()
            && (self.base | self.target | self.size) & (alignment as u64 - 1) == 0
            && self.source().end().is_some()
            && self.destination().end().is_some()
    }
    /// Translate the entire interval or return [`None`] if any byte
    /// falls outside the region or either range would overflow.
    #[must_use]
    pub const fn translate(self, addr: u64, size: u64) -> Option<u64> {
        if self.source().contains(Aperture { base: addr, size })
            && self.destination().end().is_some()
        {
            Some(self.target + (addr - self.base))
        } else {
            None
        }
    }
}
/// iATU banks are independent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// CPU to endpoint.
    Outbound,
    /// Endpoint to system memory.
    Inbound,
}
impl Direction {
    /// DBI offset of a supported unrolled index.
    #[must_use]
    pub const fn offset(self, index: u8) -> Option<usize> {
        if index as usize >= REGIONS {
            return None;
        }
        Some(
            ATU_BASE
                + ATU_SIZE
                    * (2 * index as usize
                        + match self {
                            Self::Outbound => 0,
                            Self::Inbound => 1,
                        }),
        )
    }
}

/// LTSSM state code from ELBI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ltssm(pub u8);
impl Ltssm {
    /// Active.
    pub const L0: Self = Self(0x11);
    /// In L1.
    pub const L1: Self = Self(0x14);
    /// Ready for power removal.
    pub const L2: Self = Self(0x15);
    /// Recovery through L1 idle.
    #[must_use]
    pub const fn up(self) -> bool {
        0x0d <= self.0 && self.0 <= Self::L1.0
    }
    /// Completed equalization and recovery.
    #[must_use]
    pub const fn stable(self) -> bool {
        Self::L0.0 <= self.0 && self.0 <= Self::L1.0
    }
}
/// Entry in the hardware history buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct History {
    /// LTSSM state.
    pub link: Ltssm,
    /// Power state.
    pub dstate: u8,
    /// L1 substate.
    pub substate: u8,
}
impl History {
    /// Decode one ELBI history register.
    #[must_use]
    pub const fn decode(value: u32) -> Self {
        Self {
            link: Ltssm((value >> 16) as u8 & 63),
            dstate: (value >> 8) as u8 & 7,
            substate: value as u8 & 7,
        }
    }
}
/// Integrated MSI controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Msi {
    /// Doorbell address visible to the endpoint.
    pub address: BusAddr,
    /// Number of enabled banks of 32 vectors.
    pub banks: u8,
    /// Independent interrupt wire for each bank.
    pub separate: bool,
    /// The platform and endpoint admit a high address.
    pub address64: bool,
}
impl Msi {
    /// Reject zero-width, unaligned or unrepresentable settings.
    pub fn validate(self) -> Result<()> {
        if !(1..=BANKS as u8).contains(&self.banks)
            || !self.address.is_aligned(4)
            || (!self.address64 && self.address.0 >> 32 != 0)
        {
            return Err(Invalid::Msi.into());
        }
        Ok(())
    }
}
// A host still associates owners across distinct address spaces. In
// one fabric the configuration viewport distinguishes equal MSI targets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Root {
    pub(crate) port: Port,
    pub(crate) viewport: u64,
}

/// An aligned allocation within one bank. Release through its owner
/// after the endpoint stops targeting these messages.
#[derive(Debug, PartialEq, Eq)]
pub struct MsiRange {
    pub(crate) target: BusAddr,
    pub(crate) first: u8,
    pub(crate) count: u8,
    pub(crate) owner: Root,
    pub(crate) issued: u64,
    pub(crate) generation: u64,
}
impl MsiRange {
    // Do not deliver an older capture to a newly assigned vector.
    pub(crate) const fn visible(&self, issued: u64) -> u32 {
        if self.issued <= issued {
            self.mask()
        } else {
            0
        }
    }
    /// Message within the allocation. The first is suitable for MSI,
    /// each individual message is suitable for MSI-X.
    #[must_use]
    pub const fn message(&self, index: u8) -> Option<MsiMsg> {
        if index < self.count {
            Some(MsiMsg {
                address: self.target.0,
                data: self.first as u32 + index as u32,
            })
        } else {
            None
        }
    }
    /// Bank of the interrupt route.
    #[must_use]
    pub const fn bank(&self) -> u8 {
        self.first / 32
    }
    /// First controller vector.
    #[must_use]
    pub const fn first(&self) -> u8 {
        self.first
    }
    /// Number of contiguous vectors.
    #[must_use]
    pub const fn count(&self) -> u8 {
        self.count
    }
    pub(crate) const fn mask(&self) -> u32 {
        (u32::MAX >> (32 - self.count)) << (self.first % 32)
    }
}
/// Lowest aligned group of free MSI vectors. Suitable for the
/// multi-message enable encoding in the PCI MSI capability.
#[must_use]
pub const fn group(used: u32, count: u8) -> Option<u8> {
    if !count.is_power_of_two() || count > 32 {
        return None;
    }
    let mask = u32::MAX >> (32 - count);
    let mut first = 0;
    while first < 32 {
        if used & (mask << first) == 0 {
            return Some(first);
        }
        first += count;
    }
    None
}
