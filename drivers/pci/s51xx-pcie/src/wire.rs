//! BAR, doorbell and MSI coding.
//!
//! linux: s51xx_pcie.c s51xx_pcie_probe, s51xx_pcie_request_msi_int,
//! modem_ctrl_s5100.c request_pcie_int.
use crate::{Invalid, Result, Unsupported, regs::Notification};
use hw::{MsiMsg, pci::SavedMsi};

/// Maximum conventional MSI allocation in this endpoint family.
pub const MAX_MSI: u8 = 16;
/// The first two vectors are the CP message and flow-control sources.
pub const fn vectors(count: u8) -> bool {
    count >= 2 && count <= MAX_MSI && count.is_power_of_two()
}

/// Decoded BAR0 aperture and the doorbell location inside it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Doorbell {
    base: u64,
    size: u64,
    offset: u32,
}
impl Doorbell {
    /// Doorbell at the start of an assigned memory BAR.
    pub fn assigned(base: u64, size: u64) -> Result<Self> {
        Self::new(base, size, base)
    }
    /// Use a platform-supplied doorbell address within the assigned
    /// BAR. The address and BAR base are PCI bus addresses.
    pub fn new(base: u64, size: u64, address: u64) -> Result<Self> {
        if size < 16
            || !size.is_power_of_two()
            || base == 0
            || !base.is_multiple_of(size)
            || base.checked_add(size).is_none()
            || address < base
            || !address.is_multiple_of(4)
        {
            return Err(Invalid::Doorbell.into());
        }
        let offset = address - base;
        if offset > size - 4 || offset > u64::from(u32::MAX) - 3 {
            return Err(Invalid::Doorbell.into());
        }
        Ok(Self {
            base,
            size,
            offset: offset as u32,
        })
    }
    /// BAR start.
    pub const fn base(self) -> u64 {
        self.base
    }
    /// BAR length.
    pub const fn size(self) -> u64 {
        self.size
    }
    /// Byte offset of the doorbell register.
    pub const fn offset(self) -> u32 {
        self.offset
    }
    /// Translate to the host's mapped physical aperture for an
    /// authorized secondary client such as an audio coprocessor.
    pub fn physical(self, cpu_base: u64) -> Option<u64> {
        cpu_base.checked_add(self.size)?;
        Some(cpu_base + u64::from(self.offset))
    }
    /// Compare assigned BAR dwords with the supplied mapping.
    pub const fn matches(self, low: u32, high: u32) -> bool {
        let upper = match low & 7 {
            0 => 0,
            4 => high,
            _ => return false,
        };
        self.base == ((upper as u64) << 32 | (low & !15) as u64)
    }
}

/// Encode an AP interrupt number for the endpoint register.
pub const fn encode(number: u16) -> Notification {
    Notification(0)
        .with(Notification::INDEX, number as u32)
        .with(Notification::VALID, 1)
}

/// Routed MSI source. Dedicated packet-processor vectors may be
/// allocated by the root controller independently of this range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// CP message window.
    Message,
    /// Flow-control status.
    Status,
    /// Additional endpoint source.
    Other(u8),
}
/// Snapshot after the root controller has acknowledged a vector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct Irq {
    handle: IrqHandle,
    index: u8,
}
impl Irq {
    /// Relative vector index.
    pub const fn index(self) -> u8 {
        self.index
    }
    /// Protocol source.
    pub const fn source(self) -> Source {
        match self.index {
            0 => Source::Message,
            1 => Source::Status,
            n => Source::Other(n),
        }
    }
    pub(crate) fn belongs(self, handle: IrqHandle) -> bool {
        self.handle == handle
    }
}
/// Copyable interrupt routing for the current function generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrqHandle {
    base: MsiMsg,
    count: u8,
    epoch: u64,
}
impl IrqHandle {
    pub(crate) fn new(msi: Option<SavedMsi>, count: u8, epoch: u64) -> Result<Self> {
        let m = msi.ok_or(Unsupported::Msi)?;
        if m.vectors != u16::from(count) {
            return Err(Unsupported::Msi.into());
        }
        Self::route(m.message, count, epoch)
    }
    pub(crate) fn route(base: MsiMsg, count: u8, epoch: u64) -> Result<Self> {
        if !vectors(count) || base.address & 3 != 0 || base.data & u32::from(count - 1) != 0 {
            return Err(Unsupported::Msi.into());
        }
        Ok(Self { base, count, epoch })
    }
    /// Number of assigned endpoint vectors.
    pub const fn count(self) -> u8 {
        self.count
    }
    /// Programmed interrupt destination for one relative vector.
    pub fn message(self, index: u8) -> Option<MsiMsg> {
        if index >= self.count {
            return None;
        }
        Some(MsiMsg {
            address: self.base.address,
            data: self.base.data | u32::from(index),
        })
    }
    /// Classify a captured MSI. An unrelated address or data value
    /// belongs to another allocation.
    pub fn take_irq(self, message: MsiMsg) -> Option<Irq> {
        let offset = message.data.checked_sub(self.base.data)?;
        if message.address != self.base.address || offset >= u32::from(self.count) {
            return None;
        }
        Some(Irq {
            handle: self,
            index: offset as u8,
        })
    }
}
