//! Where the interrupt pin of an Intel chipset's own devices goes, for a
//! function that has no MSI.
//!
//! What a pin of a slot is wired to is a fact of the board, which ACPI says
//! in `_PRT`. For the functions inside an Intel chipset it is a register
//! instead: for each of its device numbers, which of the eight signals
//! `PIRQA` to `PIRQH` each of the four pins drives. Those signals are inputs
//! 16 to 23 of the first I/O APIC, and `_PRT` of such a machine says the
//! same. This module has device 31 (the LPC bridge, the SMBus and their
//! neighbours); the SMBus is the one that never has MSI.
//!
//! Sources: Intel I/O Controller Hub 9 datasheet, "D31IR - Device 31
//! Interrupt Route Register"; coreboot `src/soc/intel/common/block/itss`
//! (`PCR_ITSS_PIR`, `itss_get_on_chip_dev_pirq()`). Linux takes `_PRT`.

use hw::pci::PciId;

/// The device number that this is about.
pub const DEVICE: u8 = 31;
/// Where its bridge has the base of the root complex registers, in
/// configuration space (`RCBA`).
pub const ROOT_COMPLEX: u16 = 0xf0;
/// The route of device 31 in either block (`D31IR`, `PCR_ITSS_PIR`).
const ROUTE: u64 = 0x3140;
/// The private registers of a chipset since the 100 series, where firmware
/// leaves them (`PCR_BASE_ADDRESS`), and its interrupt block in them
/// (`PID_ITSS`).
const SIDEBAND: u64 = 0xfd00_0000 + (0xc4 << 16);
/// The input of the I/O APIC that `PIRQA` is.
const PIRQA: u8 = 16;

/// Which chipset has its routes where.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chipset {
    /// From ICH7 to the 9 series: behind the base in [`ROOT_COMPLEX`].
    RootComplex,
    /// From the 100 to the 500 series: among the private registers.
    Sideband,
}

/// The chipset, by its LPC or eSPI bridge at 0:31.0.
#[must_use]
pub const fn chipset(bridge: PciId) -> Option<Chipset> {
    if bridge.vendor != 0x8086 {
        return None;
    }
    Some(match bridge.device {
        // ICH7 to ICH10, 5 to 9 series and what goes with them.
        0x27b0..=0x27bd
        | 0x2810..=0x2815
        | 0x2910..=0x2919
        | 0x3a14..=0x3a1a
        | 0x3b00..=0x3b1f
        | 0x1c40..=0x1c5f
        | 0x1e40..=0x1e5f
        | 0x8c40..=0x8c5f
        | 0x9c40..=0x9c47
        | 0x8cc0..=0x8cdf
        | 0x9cc0..=0x9cdf => Chipset::RootComplex,
        // 100 and 200 series; 300 and 400; 495; 500.
        0xa140..=0xa15f
        | 0x9d40..=0x9d5f
        | 0xa2c0..=0xa2df
        | 0xa300..=0xa31f
        | 0x9d80..=0x9d9f
        | 0x0280..=0x029f
        | 0x0680..=0x069f
        | 0x3480..=0x349f
        | 0xa080..=0xa09f
        | 0x4380..=0x439f => Chipset::Sideband,
        _ => return None,
    })
}

impl Chipset {
    /// The physical address of the route, a 16-bit register. `base` is what
    /// the bridge has in [`ROOT_COMPLEX`]; None if that is off.
    #[must_use]
    pub const fn route(self, base: u32) -> Option<u64> {
        match self {
            Self::RootComplex if base & 1 == 0 => None,
            Self::RootComplex => Some((base & 0xffff_c000) as u64 + ROUTE),
            Self::Sideband => Some(SIDEBAND + ROUTE),
        }
    }
}

/// The input of the I/O APIC for `pin` (1 is `INTA#`, as in the
/// `Interrupt Pin` register) with what the route register says. None if the
/// function has no pin, or if that was no such register.
#[must_use]
pub const fn input(route: u16, pin: u8) -> Option<u8> {
    // The fourth bit of each pin is always 0.
    if !matches!(pin, 1..=4) || route & 0x8888 != 0 {
        return None;
    }
    Some(PIRQA + (route >> (4 * (pin - 1)) & 7) as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pins_of_device_31() {
        let id = |device| chipset(PciId::new(0x8086, device));
        // q35, and a laptop of the 100 series.
        assert_eq!(id(0x2918), Some(Chipset::RootComplex));
        assert_eq!(id(0x9d4e), Some(Chipset::Sideband));
        assert_eq!(chipset(PciId::new(0x1022, 0x2918)), None);
        let base = Chipset::RootComplex.route(0xfed1_c001);
        assert_eq!(base, Some(0xfed1_f140));
        assert_eq!(Chipset::RootComplex.route(0xfed1_c000), None);
        assert_eq!(Chipset::Sideband.route(0), Some(0xfdc4_3140));
        // A to A, B to B, C to C, D to D.
        assert_eq!(input(0x3210, 1), Some(16));
        assert_eq!(input(0x3210, 4), Some(19));
        assert_eq!(input(0x7210, 4), Some(23));
        assert_eq!(input(0x3210, 0), None);
        assert_eq!(input(0xffff, 1), None);
    }
}
