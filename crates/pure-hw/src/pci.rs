//! PCI identity, as far as a pure driver needs it.
//!
//! Drivers key their quirk tables on the vendor/device pair the caller read
//! from configuration space (Linux `struct pci_device_id`, `pci_match_id()`).
//! The caller owns configuration space; the driver only compares ids.

/// A PCI vendor/device id pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PciId {
    /// Vendor id (`PCI_VENDOR_ID_*`).
    pub vendor: u16,
    /// Device id.
    pub device: u16,
}

impl PciId {
    /// An id pair.
    #[must_use]
    pub const fn new(vendor: u16, device: u16) -> Self {
        Self { vendor, device }
    }
}

impl core::fmt::Display for PciId {
    /// `vvvv:dddd`, as `lspci -n` prints it.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:04x}:{:04x}", self.vendor, self.device)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_is_lspci_style() {
        assert_eq!(std::format!("{}", PciId::new(0x8086, 0x0953)), "8086:0953");
        assert_eq!(
            PciId::new(1, 2),
            PciId {
                vendor: 1,
                device: 2
            }
        );
    }
}
