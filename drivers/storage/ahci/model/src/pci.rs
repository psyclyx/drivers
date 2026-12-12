//! The HBA's PCI configuration space, for the chipset fixups Linux makes
//! through it at probe: the Intel `PCS` port-enable register, the ICH6
//! `MAP` register, and the vendor registers that switch an Apple MCP89
//! into AHCI mode. 4 KiB (the MCP89 registers are extended space) over
//! [`ConfigBytes`], with the behaviour of those registers written here
//! from the datasheet-level description, not from the driver.

use std::cell::RefCell;

use ahci::quirks::{class, ich6, intel_pcs, mcp89_apple};
use hw::{PciConfig, PciId};
use sim::pci::{ConfigBytes, EXT_LEN};

/// The MCP89's IDE-mode class code (`PCI_CLASS_STORAGE_IDE`).
const CLASS_IDE: u32 = 0x01_0185;

/// A configuration space with the registers the chipset fixups touch.
#[derive(Debug, Clone)]
pub struct HbaConfig {
    bytes: ConfigBytes<EXT_LEN>,
    /// `PCS` bits that exist (ports the silicon has); the rest read zero.
    pcs_ports: u16,
    /// Every 32-bit configuration write, in order.
    writes: RefCell<Vec<(u16, u32)>>,
    /// MCP89: the AHCI-mode value went in while unlocked and gated.
    mcp89_ahci: RefCell<bool>,
    /// Reads answer all ones (the function left the bus).
    gone: RefCell<bool>,
}

impl HbaConfig {
    /// An AHCI-class function `id` (subsystem `subsystem`, revision 0).
    #[must_use]
    pub fn new(id: PciId, subsystem: PciId) -> Self {
        let bytes = ConfigBytes::extended()
            .with_id(id)
            .with_subsystem(subsystem)
            .with_class(class::SATA_AHCI);
        Self {
            bytes,
            pcs_ports: 0,
            writes: RefCell::new(Vec::new()),
            mcp89_ahci: RefCell::new(false),
            gone: RefCell::new(false),
        }
    }
    /// An Intel part with a `PCS` register: `ports` exist, `enabled` of
    /// them enabled by firmware.
    #[must_use]
    pub fn with_pcs(mut self, ports: u16, enabled: u16) -> Self {
        self.pcs_ports = ports;
        self.bytes.set16(intel_pcs::PCS_6, enabled & ports);
        self
    }
    /// ICH6: the `MAP` register (bits 1:0 nonzero = combined IDE mode).
    #[must_use]
    pub fn with_ich_map(self, map: u8) -> Self {
        self.bytes.set8(ich6::ICH_MAP, map);
        self
    }
    /// An Apple MCP89 as its BIOS leaves it: IDE class, not AHCI.
    #[must_use]
    pub fn mcp89_apple() -> Self {
        let c = Self::new(mcp89_apple::MCP89_SATA, mcp89_apple::APPLE_SUBSYSTEM);
        let c = Self {
            bytes: c.bytes.with_class(CLASS_IDE),
            ..c
        };
        c.bytes.set32(mcp89_apple::REG_4A4, 0x0000_0042);
        c
    }
    /// The function leaves the bus.
    pub fn vanish(&self) {
        *self.gone.borrow_mut() = true;
    }
    /// The 32-bit writes so far.
    #[must_use]
    pub fn writes(&self) -> Vec<(u16, u32)> {
        self.writes.borrow().clone()
    }
    /// `PCS` as it stands.
    #[must_use]
    pub fn pcs(&self) -> u16 {
        self.bytes.get16(intel_pcs::PCS_6)
    }
    /// Has the MCP89 switched to AHCI mode (class code now AHCI)?
    #[must_use]
    pub fn mcp89_in_ahci_mode(&self) -> bool {
        *self.mcp89_ahci.borrow()
    }
    /// Raw dword (no side effects).
    #[must_use]
    pub fn peek32(&self, offset: u16) -> u32 {
        self.bytes.get32(offset)
    }
}

impl PciConfig for HbaConfig {
    fn read32(&self, offset: u16) -> u32 {
        if *self.gone.borrow() {
            return u32::MAX;
        }
        self.bytes.read32(offset)
    }

    fn write32(&self, offset: u16, value: u32) {
        if *self.gone.borrow() {
            return;
        }
        let offset = offset & !3;
        self.writes.borrow_mut().push((offset, value));
        let pcs_dword = intel_pcs::PCS_6 & !3;
        if offset == pcs_dword {
            // PCS is the high half of 0x90; only existing ports stick.
            let shift = (intel_pcs::PCS_6 & 3) * 8;
            let keep = !(u32::from(u16::MAX) << shift);
            let pcs = (value >> shift) as u16 & self.pcs_ports;
            self.bytes
                .set32(offset, (value & keep) | (u32::from(pcs) << shift));
            return;
        }
        if offset == mcp89_apple::REG_4A4 {
            // The mode register only takes a value with the vendor unlock
            // (0xf8 bit 27) and the gate (0x54c bit 12) both set.
            let unlocked = self.bytes.get32(mcp89_apple::REG_F8) & (1 << 27) != 0;
            let gated = self.bytes.get32(mcp89_apple::REG_54C) & (1 << 12) != 0;
            if !(unlocked && gated) {
                return;
            }
            if value & 0xffff_ff00 == 0x0106_0100 {
                *self.mcp89_ahci.borrow_mut() = true;
                self.bytes.set8(0x09, 0x01);
                self.bytes.set8(0x0a, 0x06);
            }
        }
        self.bytes.set32(offset, value);
    }
}
