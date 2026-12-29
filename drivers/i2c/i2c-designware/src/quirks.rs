//! Linux's per-board tables as data: the `dw_pci_controllers[]` rows and
//! `i2c_designware_pci_ids[]` of `i2c-designware-pcidrv.c` (with what
//! each row's `setup` callback forces) and the `dev->flags` bits of
//! `i2c-designware-core.h`.
//!
//! An Intel LPSS I2C function is not here: Linux binds it with
//! `intel-lpss-pci`, which releases it from reset and hands
//! `i2c-designware-platdrv` a clock and the `i2c-*-ns` software-node
//! properties. That glue and its id table are `halos-intel-lpss`'s; its
//! output reaches this crate as plain data through
//! [`crate::Config::for_platform`].
//!
//! What Linux takes from ACPI (`SSCN`/`FMCN`/`FPCN`/`HSCN`, the
//! `I2cSerialBus` speed, `_SEM` for the Baytrail PUNIT semaphore) or the
//! device tree stays the caller's: see [`crate::Config::with_acpi`].

use hw::pci::vendor::{ATI, INTEL};
use hw::{PciId, PciKey, flags};

flags! {
    /// `dev->flags` (`i2c-designware-core.h`), bit-compatible with Linux.
    pub struct Flags(u32) {
        /// `ACCESS_INTR_MASK`: re-write the interrupt mask after every
        /// service step to retrigger a pending interrupt (AMD ACPI parts).
        INTR_MASK = 0, "ACCESS_INTR_MASK";
        /// `ACCESS_NO_IRQ_SUSPEND`: keep the interrupt through suspend
        /// (Baytrail/Cherrytrail ACPI ids).
        NO_IRQ_SUSPEND = 1, "ACCESS_NO_IRQ_SUSPEND";
        /// `ARBITRATION_SEMAPHORE`: the bus is shared with platform
        /// firmware behind a hardware semaphore (AMD PSP).
        ARBITRATION_SEMAPHORE = 2, "ARBITRATION_SEMAPHORE";
        /// `ACCESS_POLLING`: no interrupt line; `IC_INTR_MASK` stays 0 and
        /// the software mask selects from `IC_RAW_INTR_STAT`.
        POLLING = 3, "ACCESS_POLLING";
        /// `MODEL_AMD_NAVI_GPU`: AMD Navi GPU USB-C controller bus.
        MODEL_AMD_NAVI_GPU = 10, "MODEL_AMD_NAVI_GPU";
        /// `MODEL_WANGXUN_SP`: Wangxun NIC; `IC_COMP_PARAM_1` unimplemented.
        MODEL_WANGXUN_SP = 11, "MODEL_WANGXUN_SP";
    }
}

/// `TXGBE_TX_FIFO_DEPTH`.
pub const TXGBE_TX_FIFO_DEPTH: u32 = 4;
/// `TXGBE_RX_FIFO_DEPTH`.
pub const TXGBE_RX_FIFO_DEPTH: u32 = 1;

/// `struct dw_scl_sda_cfg`: the legacy per-board counts and SDA hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SclSdaCfg {
    /// Standard mode HCNT.
    pub ss_hcnt: u16,
    /// Fast mode HCNT.
    pub fs_hcnt: u16,
    /// Standard mode LCNT.
    pub ss_lcnt: u16,
    /// Fast mode LCNT.
    pub fs_lcnt: u16,
    /// `IC_SDA_HOLD` value.
    pub sda_hold_time: u32,
}

/// `mrfld_config`.
pub const MRFLD_CONFIG: SclSdaCfg = SclSdaCfg {
    ss_hcnt: 0x2f8,
    fs_hcnt: 0x87,
    ss_lcnt: 0x37b,
    fs_lcnt: 0x10a,
    sda_hold_time: 0,
};
/// `byt_config` (Baytrail and Cherrytrail).
pub const BYT_CONFIG: SclSdaCfg = SclSdaCfg {
    ss_hcnt: 0x200,
    fs_hcnt: 0x55,
    ss_lcnt: 0x200,
    fs_lcnt: 0x99,
    sda_hold_time: 0x6,
};
/// `hsw_config`.
pub const HSW_CONFIG: SclSdaCfg = SclSdaCfg {
    ss_hcnt: 0x01b0,
    fs_hcnt: 0x48,
    ss_lcnt: 0x01fb,
    fs_lcnt: 0xa0,
    sda_hold_time: 0x9,
};
/// `navi_amd_config` (no fast-mode counts: computed from the 100 MHz clock).
pub const NAVI_AMD_CONFIG: SclSdaCfg = SclSdaCfg {
    ss_hcnt: 0x1ae,
    fs_hcnt: 0,
    ss_lcnt: 0x23a,
    fs_lcnt: 0,
    sda_hold_time: 0x9,
};

/// The controller families Linux distinguishes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Chip {
    /// `medfield` (pcidrv): 25 MHz input clock.
    Medfield,
    /// `merrifield` (pcidrv): `mrfld_config`.
    Merrifield,
    /// `baytrail` (pcidrv): `byt_config`.
    Baytrail,
    /// `cherrytrail` (pcidrv): `byt_config`.
    Cherrytrail,
    /// `haswell` (pcidrv): `hsw_config`.
    Haswell,
    /// `elkhartlake` (pcidrv, the PSE I2C): 100 MHz input clock.
    Elkhartlake,
    /// `navi_amd` (pcidrv): polling, standard mode, `navi_amd_config`.
    NaviAmd,
    /// A controller described by the firmware (device tree, ACPI, or a
    /// parent driver's software node such as `intel-lpss`'s;
    /// `i2c-designware-platdrv`), with no table row.
    Platform,
}

/// One board row: what Linux knows about a PCI function before reading
/// the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The family.
    pub chip: Chip,
    /// `dev->flags` the row (or its `setup`) sets.
    pub flags: Flags,
    /// `scl_sda_cfg`.
    pub scl_sda: Option<SclSdaCfg>,
    /// `get_clk_rate_khz` (`None`: counts come from the table or the
    /// registers).
    pub clk_khz: Option<u32>,
    /// A bus speed the row's `setup` forces.
    pub bus_freq_hz: Option<u32>,
}

impl Board {
    const fn pcidrv(chip: Chip, scl_sda: Option<SclSdaCfg>, clk_khz: Option<u32>) -> Self {
        Self {
            chip,
            flags: Flags::NONE,
            scl_sda,
            clk_khz,
            bus_freq_hz: None,
        }
    }

    /// `[medfield]`: `mfld_get_clk_rate_khz` = 25000.
    pub const MEDFIELD: Self = Self::pcidrv(Chip::Medfield, None, Some(25_000));
    /// `[merrifield]`.
    pub const MERRIFIELD: Self = Self::pcidrv(Chip::Merrifield, Some(MRFLD_CONFIG), None);
    /// `[baytrail]`.
    pub const BAYTRAIL: Self = Self::pcidrv(Chip::Baytrail, Some(BYT_CONFIG), None);
    /// `[cherrytrail]`.
    pub const CHERRYTRAIL: Self = Self::pcidrv(Chip::Cherrytrail, Some(BYT_CONFIG), None);
    /// `[haswell]`.
    pub const HASWELL: Self = Self::pcidrv(Chip::Haswell, Some(HSW_CONFIG), None);
    /// `[elkhartlake]`: `ehl_get_clk_rate_khz` = 100000.
    pub const ELKHARTLAKE: Self = Self::pcidrv(Chip::Elkhartlake, None, Some(100_000));
    /// `[navi_amd]`: `navi_amd_setup` sets `MODEL_AMD_NAVI_GPU |
    /// ACCESS_POLLING` and standard mode; 100 MHz clock.
    pub const NAVI_AMD: Self = Self {
        flags: Flags(Flags::MODEL_AMD_NAVI_GPU.0 | Flags::POLLING.0),
        bus_freq_hz: Some(crate::timing::I2C_MAX_STANDARD_MODE_FREQ),
        ..Self::pcidrv(Chip::NaviAmd, Some(NAVI_AMD_CONFIG), Some(100_000))
    };

    /// A firmware-described controller with input clock `clk_khz`.
    #[must_use]
    pub const fn platform(clk_khz: Option<u32>) -> Self {
        Self::pcidrv(Chip::Platform, None, clk_khz)
    }
}

/// `i2c_designware_pci_ids[]`.
pub const PCIDRV_IDS: &[(PciId, Chip)] = &[
    // Medfield
    (PciId::new(INTEL, 0x0817), Chip::Medfield),
    (PciId::new(INTEL, 0x0818), Chip::Medfield),
    (PciId::new(INTEL, 0x0819), Chip::Medfield),
    (PciId::new(INTEL, 0x082c), Chip::Medfield),
    (PciId::new(INTEL, 0x082d), Chip::Medfield),
    (PciId::new(INTEL, 0x082e), Chip::Medfield),
    // Merrifield
    (PciId::new(INTEL, 0x1195), Chip::Merrifield),
    (PciId::new(INTEL, 0x1196), Chip::Merrifield),
    // Baytrail
    (PciId::new(INTEL, 0x0f41), Chip::Baytrail),
    (PciId::new(INTEL, 0x0f42), Chip::Baytrail),
    (PciId::new(INTEL, 0x0f43), Chip::Baytrail),
    (PciId::new(INTEL, 0x0f44), Chip::Baytrail),
    (PciId::new(INTEL, 0x0f45), Chip::Baytrail),
    (PciId::new(INTEL, 0x0f46), Chip::Baytrail),
    (PciId::new(INTEL, 0x0f47), Chip::Baytrail),
    // Haswell
    (PciId::new(INTEL, 0x9c61), Chip::Haswell),
    (PciId::new(INTEL, 0x9c62), Chip::Haswell),
    // Braswell / Cherrytrail
    (PciId::new(INTEL, 0x22c1), Chip::Cherrytrail),
    (PciId::new(INTEL, 0x22c2), Chip::Cherrytrail),
    (PciId::new(INTEL, 0x22c3), Chip::Cherrytrail),
    (PciId::new(INTEL, 0x22c4), Chip::Cherrytrail),
    (PciId::new(INTEL, 0x22c5), Chip::Cherrytrail),
    (PciId::new(INTEL, 0x22c6), Chip::Cherrytrail),
    (PciId::new(INTEL, 0x22c7), Chip::Cherrytrail),
    // Elkhart Lake (PSE I2C)
    (PciId::new(INTEL, 0x4bb9), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bba), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bbb), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bbc), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bbd), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bbe), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bbf), Chip::Elkhartlake),
    (PciId::new(INTEL, 0x4bc0), Chip::Elkhartlake),
    // AMD NAVI
    (PciId::new(ATI, 0x7314), Chip::NaviAmd),
    (PciId::new(ATI, 0x73a4), Chip::NaviAmd),
    (PciId::new(ATI, 0x73e4), Chip::NaviAmd),
    (PciId::new(ATI, 0x73c4), Chip::NaviAmd),
    (PciId::new(ATI, 0x7444), Chip::NaviAmd),
    (PciId::new(ATI, 0x7464), Chip::NaviAmd),
];

/// The board row `i2c-designware-pcidrv` binds the function `key` with;
/// `None` if it does not (an LPSS function is `intel-lpss-pci`'s). `medfield`'s
/// `mfld_setup` forces standard mode on `0x0817`.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    let id = key.id;
    if let Some(&(_, chip)) = PCIDRV_IDS.iter().find(|(i, _)| *i == id) {
        let b = match chip {
            Chip::Medfield => {
                let mut b = Board::MEDFIELD;
                if id.device == 0x0817 {
                    b.bus_freq_hz = Some(crate::timing::I2C_MAX_STANDARD_MODE_FREQ);
                }
                b
            }
            Chip::Merrifield => Board::MERRIFIELD,
            Chip::Baytrail => Board::BAYTRAIL,
            Chip::Cherrytrail => Board::CHERRYTRAIL,
            Chip::Haswell => Board::HASWELL,
            Chip::Elkhartlake => Board::ELKHARTLAKE,
            Chip::NaviAmd => Board::NAVI_AMD,
            Chip::Platform => Board::platform(None),
        };
        return Some(b);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows() {
        let byt = board_for(PciKey::new(PciId::new(INTEL, 0x0f41))).unwrap();
        assert_eq!(byt.scl_sda, Some(BYT_CONFIG));
        assert_eq!(byt.clk_khz, None);
        let mfld = board_for(PciKey::new(PciId::new(INTEL, 0x0817))).unwrap();
        assert_eq!(
            (mfld.clk_khz, mfld.bus_freq_hz),
            (Some(25_000), Some(100_000))
        );
        assert_eq!(
            board_for(PciKey::new(PciId::new(INTEL, 0x0818)))
                .unwrap()
                .bus_freq_hz,
            None
        );
        let navi = board_for(PciKey::new(PciId::new(ATI, 0x7314))).unwrap();
        assert!(
            navi.flags
                .contains(Flags::POLLING | Flags::MODEL_AMD_NAVI_GPU)
        );
        // LPSS functions (Sunrise Point, Alder Lake-P) are intel-lpss-pci's.
        assert_eq!(board_for(PciKey::new(PciId::new(INTEL, 0x9d60))), None);
        assert_eq!(board_for(PciKey::new(PciId::new(INTEL, 0x51e8))), None);
        assert_eq!(board_for(PciKey::new(PciId::new(INTEL, 0x1234))), None);
        assert_eq!(board_for(PciKey::new(PciId::new(0x1b36, 0x0f41))), None);
        assert_eq!(Flags::POLLING.0, 1 << 3);
        assert_eq!(Flags::MODEL_WANGXUN_SP.0, 1 << 11);
        // No id appears twice.
        for (i, (a, _)) in PCIDRV_IDS.iter().enumerate() {
            assert!(PCIDRV_IDS[i + 1..].iter().all(|(b, _)| b != a), "{a:?}");
        }
        assert_eq!(PCIDRV_IDS.len(), 38);
    }
}
