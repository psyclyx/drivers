//! Linux's per-board tables as data: the `dw_pci_controllers[]` rows and
//! `i2c_designware_pci_ids[]` of `i2c-designware-pcidrv.c` (with what
//! each row's `setup` callback forces), the Intel LPSS I2C rows of
//! `drivers/mfd/intel-lpss-pci.c` (input clock and the `i2c-*-ns`
//! software-node properties `i2c-designware-platdrv.c` consumes), and the
//! `dev->flags` bits of `i2c-designware-core.h`.
//!
//! What Linux takes from ACPI (`SSCN`/`FMCN`/`FPCN`/`HSCN`, the
//! `I2cSerialBus` speed, `_SEM` for the Baytrail PUNIT semaphore) or the
//! device tree stays the caller's: see [`crate::Config::with_acpi`].

use pure_hw::{PciId, flags};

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

/// The Intel LPSS I2C variants of `intel-lpss-pci.c` (`*_i2c_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Lpss {
    /// `spt_i2c_info`: Sunrise Point; 120 MHz, SDA hold 230 ns.
    Spt,
    /// `bxt_i2c_info`: Broxton and most later parts; 133 MHz, SDA hold
    /// 42 ns, SDA fall 171 ns, SCL fall 208 ns.
    Bxt,
    /// `apl_i2c_info`: Apollo Lake; 133 MHz, 207/171/208 ns.
    Apl,
    /// `glk_i2c_info`: Gemini Lake; 133 MHz, 313/171/290 ns.
    Glk,
    /// `cnl_i2c_info`: Cannon Lake; 216 MHz, SDA hold 230 ns.
    Cnl,
    /// `ehl_i2c_info`: Elkhart Lake LPSS and newer; 100 MHz, 42/171/208 ns.
    Ehl,
}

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
    /// An Intel LPSS I2C function (`intel-lpss-pci` + `i2c-designware-platdrv`).
    Lpss(Lpss),
    /// A controller described only by the firmware (device tree or ACPI,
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
    /// `i2c-sda-hold-time-ns` (LPSS), converted with the clock.
    pub sda_hold_ns: u32,
    /// `i2c-sda-falling-time-ns` (LPSS; 0 = Linux's 300 ns default).
    pub sda_fall_ns: u32,
    /// `i2c-scl-falling-time-ns` (LPSS; 0 = 300 ns).
    pub scl_fall_ns: u32,
}

impl Board {
    const fn pcidrv(chip: Chip, scl_sda: Option<SclSdaCfg>, clk_khz: Option<u32>) -> Self {
        Self {
            chip,
            flags: Flags::NONE,
            scl_sda,
            clk_khz,
            bus_freq_hz: None,
            sda_hold_ns: 0,
            sda_fall_ns: 0,
            scl_fall_ns: 0,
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

    /// The LPSS row for `kind`: `clk_rate` and the software-node timings.
    #[must_use]
    pub const fn lpss(kind: Lpss) -> Self {
        let (clk_khz, hold, sda_f, scl_f) = match kind {
            Lpss::Spt => (120_000, 230, 0, 0),
            Lpss::Bxt => (133_000, 42, 171, 208),
            Lpss::Apl => (133_000, 207, 171, 208),
            Lpss::Glk => (133_000, 313, 171, 290),
            Lpss::Cnl => (216_000, 230, 0, 0),
            Lpss::Ehl => (100_000, 42, 171, 208),
        };
        Self {
            chip: Chip::Lpss(kind),
            flags: Flags::NONE,
            scl_sda: None,
            clk_khz: Some(clk_khz),
            bus_freq_hz: None,
            sda_hold_ns: hold,
            sda_fall_ns: sda_f,
            scl_fall_ns: scl_f,
        }
    }

    /// Is this an LPSS function (registers at BAR 0 offset 0, the LPSS
    /// private block at 0x200; see [`crate::lpss::init`])?
    #[must_use]
    pub const fn is_lpss(&self) -> bool {
        matches!(self.chip, Chip::Lpss(_))
    }
}

/// `PCI_VENDOR_ID_INTEL`.
pub const VENDOR_INTEL: u16 = 0x8086;
/// `PCI_VENDOR_ID_ATI` (AMD graphics).
pub const VENDOR_ATI: u16 = 0x1002;

/// `i2c_designware_pci_ids[]`.
pub const PCIDRV_IDS: &[(PciId, Chip)] = &[
    // Medfield
    (PciId::new(VENDOR_INTEL, 0x0817), Chip::Medfield),
    (PciId::new(VENDOR_INTEL, 0x0818), Chip::Medfield),
    (PciId::new(VENDOR_INTEL, 0x0819), Chip::Medfield),
    (PciId::new(VENDOR_INTEL, 0x082c), Chip::Medfield),
    (PciId::new(VENDOR_INTEL, 0x082d), Chip::Medfield),
    (PciId::new(VENDOR_INTEL, 0x082e), Chip::Medfield),
    // Merrifield
    (PciId::new(VENDOR_INTEL, 0x1195), Chip::Merrifield),
    (PciId::new(VENDOR_INTEL, 0x1196), Chip::Merrifield),
    // Baytrail
    (PciId::new(VENDOR_INTEL, 0x0f41), Chip::Baytrail),
    (PciId::new(VENDOR_INTEL, 0x0f42), Chip::Baytrail),
    (PciId::new(VENDOR_INTEL, 0x0f43), Chip::Baytrail),
    (PciId::new(VENDOR_INTEL, 0x0f44), Chip::Baytrail),
    (PciId::new(VENDOR_INTEL, 0x0f45), Chip::Baytrail),
    (PciId::new(VENDOR_INTEL, 0x0f46), Chip::Baytrail),
    (PciId::new(VENDOR_INTEL, 0x0f47), Chip::Baytrail),
    // Haswell
    (PciId::new(VENDOR_INTEL, 0x9c61), Chip::Haswell),
    (PciId::new(VENDOR_INTEL, 0x9c62), Chip::Haswell),
    // Braswell / Cherrytrail
    (PciId::new(VENDOR_INTEL, 0x22c1), Chip::Cherrytrail),
    (PciId::new(VENDOR_INTEL, 0x22c2), Chip::Cherrytrail),
    (PciId::new(VENDOR_INTEL, 0x22c3), Chip::Cherrytrail),
    (PciId::new(VENDOR_INTEL, 0x22c4), Chip::Cherrytrail),
    (PciId::new(VENDOR_INTEL, 0x22c5), Chip::Cherrytrail),
    (PciId::new(VENDOR_INTEL, 0x22c6), Chip::Cherrytrail),
    (PciId::new(VENDOR_INTEL, 0x22c7), Chip::Cherrytrail),
    // Elkhart Lake (PSE I2C)
    (PciId::new(VENDOR_INTEL, 0x4bb9), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bba), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bbb), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bbc), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bbd), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bbe), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bbf), Chip::Elkhartlake),
    (PciId::new(VENDOR_INTEL, 0x4bc0), Chip::Elkhartlake),
    // AMD NAVI
    (PciId::new(VENDOR_ATI, 0x7314), Chip::NaviAmd),
    (PciId::new(VENDOR_ATI, 0x73a4), Chip::NaviAmd),
    (PciId::new(VENDOR_ATI, 0x73e4), Chip::NaviAmd),
    (PciId::new(VENDOR_ATI, 0x73c4), Chip::NaviAmd),
    (PciId::new(VENDOR_ATI, 0x7444), Chip::NaviAmd),
    (PciId::new(VENDOR_ATI, 0x7464), Chip::NaviAmd),
];

/// The I2C rows of `intel_lpss_pci_ids[]` (Intel device ids), generated
/// from `drivers/mfd/intel-lpss-pci.c`; the comment is Linux's platform
/// heading.
pub const LPSS_I2C_IDS: &[(u16, Lpss)] = &[
    (0x02c5, Lpss::Cnl), // CML-LP
    (0x02c6, Lpss::Cnl), // CML-LP
    (0x02e8, Lpss::Cnl), // CML-LP
    (0x02e9, Lpss::Cnl), // CML-LP
    (0x02ea, Lpss::Cnl), // CML-LP
    (0x02eb, Lpss::Cnl), // CML-LP
    (0x06e8, Lpss::Cnl), // CML-H
    (0x06e9, Lpss::Cnl), // CML-H
    (0x06ea, Lpss::Cnl), // CML-H
    (0x06eb, Lpss::Cnl), // CML-H
    (0x0aac, Lpss::Bxt), // BXT A-Step
    (0x0aae, Lpss::Bxt), // BXT A-Step
    (0x0ab0, Lpss::Bxt), // BXT A-Step
    (0x0ab2, Lpss::Bxt), // BXT A-Step
    (0x0ab4, Lpss::Bxt), // BXT A-Step
    (0x0ab6, Lpss::Bxt), // BXT A-Step
    (0x0ab8, Lpss::Bxt), // BXT A-Step
    (0x0aba, Lpss::Bxt), // BXT A-Step
    (0x1aac, Lpss::Bxt), // BXT B-Step
    (0x1aae, Lpss::Bxt), // BXT B-Step
    (0x1ab0, Lpss::Bxt), // BXT B-Step
    (0x1ab2, Lpss::Bxt), // BXT B-Step
    (0x1ab4, Lpss::Bxt), // BXT B-Step
    (0x1ab6, Lpss::Bxt), // BXT B-Step
    (0x1ab8, Lpss::Bxt), // BXT B-Step
    (0x1aba, Lpss::Bxt), // BXT B-Step
    (0x31ac, Lpss::Glk), // GLK
    (0x31ae, Lpss::Glk), // GLK
    (0x31b0, Lpss::Glk), // GLK
    (0x31b2, Lpss::Glk), // GLK
    (0x31b4, Lpss::Glk), // GLK
    (0x31b6, Lpss::Glk), // GLK
    (0x31b8, Lpss::Glk), // GLK
    (0x31ba, Lpss::Glk), // GLK
    (0x34c5, Lpss::Bxt), // ICL-LP
    (0x34c6, Lpss::Bxt), // ICL-LP
    (0x34e8, Lpss::Bxt), // ICL-LP
    (0x34e9, Lpss::Bxt), // ICL-LP
    (0x34ea, Lpss::Bxt), // ICL-LP
    (0x34eb, Lpss::Bxt), // ICL-LP
    (0x43ad, Lpss::Bxt), // TGL-H
    (0x43ae, Lpss::Bxt), // TGL-H
    (0x43d8, Lpss::Bxt), // TGL-H
    (0x43e8, Lpss::Bxt), // TGL-H
    (0x43e9, Lpss::Bxt), // TGL-H
    (0x43ea, Lpss::Bxt), // TGL-H
    (0x43eb, Lpss::Bxt), // TGL-H
    (0x4b44, Lpss::Ehl), // EHL
    (0x4b45, Lpss::Ehl), // EHL
    (0x4b4b, Lpss::Ehl), // EHL
    (0x4b4c, Lpss::Ehl), // EHL
    (0x4b78, Lpss::Ehl), // EHL
    (0x4b79, Lpss::Ehl), // EHL
    (0x4b7a, Lpss::Ehl), // EHL
    (0x4b7b, Lpss::Ehl), // EHL
    (0x4d50, Lpss::Ehl), // WCL
    (0x4d51, Lpss::Ehl), // WCL
    (0x4d78, Lpss::Ehl), // WCL
    (0x4d79, Lpss::Ehl), // WCL
    (0x4d7a, Lpss::Ehl), // WCL
    (0x4d7b, Lpss::Ehl), // WCL
    (0x4dc5, Lpss::Bxt), // JSL
    (0x4dc6, Lpss::Bxt), // JSL
    (0x4de8, Lpss::Bxt), // JSL
    (0x4de9, Lpss::Bxt), // JSL
    (0x4dea, Lpss::Bxt), // JSL
    (0x4deb, Lpss::Bxt), // JSL
    (0x51c5, Lpss::Bxt), // ADL-P
    (0x51c6, Lpss::Bxt), // ADL-P
    (0x51d8, Lpss::Bxt), // ADL-P
    (0x51d9, Lpss::Bxt), // ADL-P
    (0x51e8, Lpss::Bxt), // ADL-P
    (0x51e9, Lpss::Bxt), // ADL-P
    (0x51ea, Lpss::Bxt), // ADL-P
    (0x51eb, Lpss::Bxt), // ADL-P
    (0x54c5, Lpss::Bxt), // ADL-M
    (0x54c6, Lpss::Bxt), // ADL-M
    (0x54e8, Lpss::Bxt), // ADL-M
    (0x54e9, Lpss::Bxt), // ADL-M
    (0x54ea, Lpss::Bxt), // ADL-M
    (0x54eb, Lpss::Bxt), // ADL-M
    (0x5aac, Lpss::Apl), // APL
    (0x5aae, Lpss::Apl), // APL
    (0x5ab0, Lpss::Apl), // APL
    (0x5ab2, Lpss::Apl), // APL
    (0x5ab4, Lpss::Apl), // APL
    (0x5ab6, Lpss::Apl), // APL
    (0x5ab8, Lpss::Apl), // APL
    (0x5aba, Lpss::Apl), // APL
    (0x6e4c, Lpss::Ehl), // NVL-S
    (0x6e4d, Lpss::Ehl), // NVL-S
    (0x6e4e, Lpss::Ehl), // NVL-S
    (0x6e4f, Lpss::Ehl), // NVL-S
    (0x6e7a, Lpss::Ehl), // NVL-S
    (0x6e7b, Lpss::Ehl), // NVL-S
    (0x7750, Lpss::Bxt), // ARL-H
    (0x7751, Lpss::Bxt), // ARL-H
    (0x7778, Lpss::Bxt), // ARL-H
    (0x7779, Lpss::Bxt), // ARL-H
    (0x777a, Lpss::Bxt), // ARL-H
    (0x777b, Lpss::Bxt), // ARL-H
    (0x7a4c, Lpss::Bxt), // RPL-S
    (0x7a4d, Lpss::Bxt), // RPL-S
    (0x7a4e, Lpss::Bxt), // RPL-S
    (0x7a4f, Lpss::Bxt), // RPL-S
    (0x7a7c, Lpss::Bxt), // RPL-S
    (0x7a7d, Lpss::Bxt), // RPL-S
    (0x7acc, Lpss::Bxt), // ADL-S
    (0x7acd, Lpss::Bxt), // ADL-S
    (0x7ace, Lpss::Bxt), // ADL-S
    (0x7acf, Lpss::Bxt), // ADL-S
    (0x7afc, Lpss::Bxt), // ADL-S
    (0x7afd, Lpss::Bxt), // ADL-S
    (0x7e50, Lpss::Bxt), // MTL-P
    (0x7e51, Lpss::Bxt), // MTL-P
    (0x7e78, Lpss::Bxt), // MTL-P
    (0x7e79, Lpss::Bxt), // MTL-P
    (0x7e7a, Lpss::Bxt), // MTL-P
    (0x7e7b, Lpss::Bxt), // MTL-P
    (0x7f4c, Lpss::Bxt), // MTP-S
    (0x7f4d, Lpss::Bxt), // MTP-S
    (0x7f4e, Lpss::Bxt), // MTP-S
    (0x7f4f, Lpss::Bxt), // MTP-S
    (0x7f7a, Lpss::Bxt), // MTP-S
    (0x7f7b, Lpss::Bxt), // MTP-S
    (0x98c5, Lpss::Bxt), // LKF
    (0x98c6, Lpss::Bxt), // LKF
    (0x98e8, Lpss::Bxt), // LKF
    (0x98e9, Lpss::Bxt), // LKF
    (0x98ea, Lpss::Bxt), // LKF
    (0x98eb, Lpss::Bxt), // LKF
    (0x9d60, Lpss::Spt), // SPT-LP
    (0x9d61, Lpss::Spt), // SPT-LP
    (0x9d62, Lpss::Spt), // SPT-LP
    (0x9d63, Lpss::Spt), // SPT-LP
    (0x9d64, Lpss::Spt), // SPT-LP
    (0x9d65, Lpss::Spt), // SPT-LP
    (0x9dc5, Lpss::Cnl), // CNL-LP
    (0x9dc6, Lpss::Cnl), // CNL-LP
    (0x9de8, Lpss::Cnl), // CNL-LP
    (0x9de9, Lpss::Cnl), // CNL-LP
    (0x9dea, Lpss::Cnl), // CNL-LP
    (0x9deb, Lpss::Cnl), // CNL-LP
    (0xa0c5, Lpss::Spt), // TGL-LP
    (0xa0c6, Lpss::Spt), // TGL-LP
    (0xa0d8, Lpss::Spt), // TGL-LP
    (0xa0d9, Lpss::Spt), // TGL-LP
    (0xa0e8, Lpss::Spt), // TGL-LP
    (0xa0e9, Lpss::Spt), // TGL-LP
    (0xa0ea, Lpss::Spt), // TGL-LP
    (0xa0eb, Lpss::Spt), // TGL-LP
    (0xa160, Lpss::Spt), // SPT-H
    (0xa161, Lpss::Spt), // SPT-H
    (0xa162, Lpss::Spt), // SPT-H
    (0xa2e0, Lpss::Spt), // KBL-H
    (0xa2e1, Lpss::Spt), // KBL-H
    (0xa2e2, Lpss::Spt), // KBL-H
    (0xa2e3, Lpss::Spt), // KBL-H
    (0xa368, Lpss::Cnl), // CNL-H
    (0xa369, Lpss::Cnl), // CNL-H
    (0xa36a, Lpss::Cnl), // CNL-H
    (0xa36b, Lpss::Cnl), // CNL-H
    (0xa3e0, Lpss::Spt), // CML-V
    (0xa3e1, Lpss::Spt), // CML-V
    (0xa3e2, Lpss::Spt), // CML-V
    (0xa3e3, Lpss::Spt), // CML-V
    (0xa850, Lpss::Ehl), // LNL-M
    (0xa851, Lpss::Ehl), // LNL-M
    (0xa878, Lpss::Ehl), // LNL-M
    (0xa879, Lpss::Ehl), // LNL-M
    (0xa87a, Lpss::Ehl), // LNL-M
    (0xa87b, Lpss::Ehl), // LNL-M
    (0xd350, Lpss::Ehl), // NVL-H
    (0xd351, Lpss::Ehl), // NVL-H
    (0xd378, Lpss::Ehl), // NVL-H
    (0xd379, Lpss::Ehl), // NVL-H
    (0xd37a, Lpss::Ehl), // NVL-H
    (0xd37b, Lpss::Ehl), // NVL-H
    (0xe350, Lpss::Ehl), // PTL-H
    (0xe351, Lpss::Ehl), // PTL-H
    (0xe378, Lpss::Ehl), // PTL-H
    (0xe379, Lpss::Ehl), // PTL-H
    (0xe37a, Lpss::Ehl), // PTL-H
    (0xe37b, Lpss::Ehl), // PTL-H
    (0xe450, Lpss::Ehl), // PTL-P
    (0xe451, Lpss::Ehl), // PTL-P
    (0xe478, Lpss::Ehl), // PTL-P
    (0xe479, Lpss::Ehl), // PTL-P
    (0xe47a, Lpss::Ehl), // PTL-P
    (0xe47b, Lpss::Ehl), // PTL-P
];

/// The board row Linux binds `id` with: `i2c-designware-pcidrv` first,
/// then the LPSS I2C rows; `None` if neither binds it. `medfield`'s
/// `mfld_setup` forces standard mode on `0x0817`.
#[must_use]
pub fn board_for(id: PciId) -> Option<Board> {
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
            Chip::Lpss(k) => Board::lpss(k),
            Chip::Platform => Board::platform(None),
        };
        return Some(b);
    }
    if id.vendor != VENDOR_INTEL {
        return None;
    }
    LPSS_I2C_IDS
        .iter()
        .find(|(d, _)| *d == id.device)
        .map(|&(_, k)| Board::lpss(k))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows() {
        let byt = board_for(PciId::new(VENDOR_INTEL, 0x0f41)).unwrap();
        assert_eq!(byt.scl_sda, Some(BYT_CONFIG));
        assert_eq!(byt.clk_khz, None);
        let mfld = board_for(PciId::new(VENDOR_INTEL, 0x0817)).unwrap();
        assert_eq!(
            (mfld.clk_khz, mfld.bus_freq_hz),
            (Some(25_000), Some(100_000))
        );
        assert_eq!(
            board_for(PciId::new(VENDOR_INTEL, 0x0818))
                .unwrap()
                .bus_freq_hz,
            None
        );
        let navi = board_for(PciId::new(VENDOR_ATI, 0x7314)).unwrap();
        assert!(
            navi.flags
                .contains(Flags::POLLING | Flags::MODEL_AMD_NAVI_GPU)
        );
        let spt = board_for(PciId::new(VENDOR_INTEL, 0x9d60)).unwrap();
        assert_eq!(spt, Board::lpss(Lpss::Spt));
        assert!(spt.is_lpss());
        let adl = board_for(PciId::new(VENDOR_INTEL, 0x51e8)).unwrap();
        assert_eq!(adl.chip, Chip::Lpss(Lpss::Bxt));
        assert_eq!(board_for(PciId::new(VENDOR_INTEL, 0x1234)), None);
        assert_eq!(board_for(PciId::new(0x1b36, 0x0f41)), None);
        assert_eq!(LPSS_I2C_IDS.len(), 190);
        assert_eq!(Flags::POLLING.0, 1 << 3);
        assert_eq!(Flags::MODEL_WANGXUN_SP.0, 1 << 11);
        // No id appears twice across the two tables.
        for (i, (a, _)) in LPSS_I2C_IDS.iter().enumerate() {
            assert!(LPSS_I2C_IDS[i + 1..].iter().all(|(b, _)| b != a), "{a:#x}");
            assert!(PCIDRV_IDS.iter().all(|(p, _)| p.device != *a));
        }
    }
}
