//! Silicon match and workaround selection.
//! linux: `include/bcmdevs.h` BCM4390_CHIP_GRPID, `dhd_pcie.c`
//! dhdpcie_chipmatch, dhdpcie_chip_specific_init and
//! dhd_bus_support_dar_sec_status.
use hw::{PciKey, pci::vendor};

/// PCI device ID and corresponding chipcommon ID. Both programmed
/// dual-band IDs and bare chip IDs occur.
pub const DEVICES: [(u16, u16); 4] = [
    (0x4438, 0x4390),
    (0x4439, 0x4394),
    (0x4390, 0x4390),
    (0x4394, 0x4394),
];
/// Return the nominal chip family. Enumerate NCI for the actual
/// revisions before applying changes to the silicon.
pub fn identify(key: PciKey) -> Option<u16> {
    if key.id.vendor != vendor::BROADCOM {
        return None;
    }
    DEVICES
        .iter()
        .find(|(device, _)| *device == key.id.device)
        .map(|(_, chip)| *chip)
}
hw::flags! {
    /// Revision-specific hardware behavior.
    pub struct Quirks(u8){
        /// PMU PFM regulator kickstart.
        KICKSTART=0,"pfm-kickstart";
        /// No direct access register for secure ROM boot status.
        NO_SECURITY_STATUS=1,"no-dar-security-status";
        /// Hold the direct-access WLAN power request through ARM boot.
        DAR_COLD_BOOT=2,"dar-cold-boot";
    }
}
impl Quirks {
    /// Workaround selected before NCI discovery.
    pub const fn for_revision(revision: u8) -> Self {
        if matches!(revision, 2 | 5) {
            Self::KICKSTART
        } else {
            Self::NONE
        }
    }
    /// Include PCIe core behavior after discovery.
    pub fn detected(revision: u8, pcie: u8) -> Self {
        let mut q = Self::for_revision(revision);
        if pcie < 74 || pcie == 128 {
            q |= Self::NO_SECURITY_STATUS;
        }
        if pcie >= 68 {
            q |= Self::DAR_COLD_BOOT;
        }
        q
    }
}
