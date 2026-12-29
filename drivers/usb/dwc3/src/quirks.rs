//! What Linux knows about each integration of the core: the device
//! properties `dwc3_get_properties()` reads (`snps,*` booleans as a
//! [`Quirks`] set, the values as [`Properties`] fields), and the PCI glue
//! tables of `dwc3-pci.c` and `dwc3-haps.c` that supply them for PCI
//! functions ([`board_for`]). A platform caller fills [`Properties`] from
//! its firmware description (device tree, ACPI `_DSD`) instead.
//!
//! Resolved once at attach and never mutated: what the core reveals about
//! itself is [`crate::ctrl::Detected`].

use hw::pci::{PciKey, vendor};
use usb::wire::ch9::Speed;

use crate::wire::hwparams::SspRate;

hw::flags! {
    /// The boolean device properties of `dwc3_get_properties()` (and the
    /// glue's), one bit each, named after the property.
    pub struct Quirks(u64) {
        /// The U2 PHY must not be suspended.
        DIS_U2_SUSPHY = 0, "snps,dis_u2_susphy_quirk";
        /// The U3 PHY must not be suspended.
        DIS_U3_SUSPHY = 1, "snps,dis_u3_susphy_quirk";
        /// Keep `GUSB2PHYCFG.ENBLSLPM` clear.
        DIS_ENBLSLPM = 2, "snps,dis_enblslpm_quirk";
        /// `GCTL.U2EXIT_LFPS`.
        U2EXIT_LFPS = 3, "snps,u2exit_lfps_quirk";
        /// `GUSB3PIPECTL.U2SSINP3OK`.
        U2SS_INP3 = 4, "snps,u2ss_inp3_quirk";
        /// `GUSB3PIPECTL.REQP1P2P3`.
        REQ_P1P2P3 = 5, "snps,req_p1p2p3_quirk";
        /// `GUSB3PIPECTL.DEP1P2P3 = 1`.
        DEL_P1P2P3 = 6, "snps,del_p1p2p3_quirk";
        /// `GUSB3PIPECTL.DEPOCHANGE`.
        DEL_PHY_POWER_CHG = 7, "snps,del_phy_power_chg_quirk";
        /// `GUSB3PIPECTL.LFPSFILT`.
        LFPS_FILTER = 8, "snps,lfps_filter_quirk";
        /// `GUSB3PIPECTL.RX_DETOPOLL`.
        RX_DETECT_POLL = 9, "snps,rx_detect_poll_quirk";
        /// Program `GUSB3PIPECTL.TX_DEEPH` from [`Properties::tx_de_emphasis`].
        TX_DE_EMPHASIS = 10, "snps,tx_de_emphasis_quirk";
        /// `GCTL.DISSCRAMBLE` (FPGA builds only).
        DISABLE_SCRAMBLE = 11, "snps,disable_scramble_quirk";
        /// Never accept U1.
        DIS_U1_ENTRY = 12, "snps,dis-u1-entry-quirk";
        /// Never accept U2.
        DIS_U2_ENTRY = 13, "snps,dis-u2-entry-quirk";
        /// `GUSB3PIPECTL.DISRXDETINP3`.
        DIS_RXDET_INP3 = 14, "snps,dis_rxdet_inp3_quirk";
        /// Clear `GUSB2PHYCFG.U2_FREECLK_EXISTS`.
        DIS_U2_FREECLK_EXISTS = 15, "snps,dis-u2-freeclk-exists-quirk";
        /// Clear `GUSB3PIPECTL.DEPOCHANGE`.
        DIS_DEL_PHY_POWER_CHG = 16, "snps,dis-del-phy-power-chg-quirk";
        /// `GUCTL1.TX_IPGAP_LINECHECK_DIS`.
        DIS_TX_IPGAP_LINECHECK = 17, "snps,dis-tx-ipgap-linecheck-quirk";
        /// `GUCTL1.PARKMODE_DISABLE_SS`.
        PARKMODE_DISABLE_SS = 18, "snps,parkmode-disable-ss-quirk";
        /// `GUCTL1.PARKMODE_DISABLE_HS`.
        PARKMODE_DISABLE_HS = 19, "snps,parkmode-disable-hs-quirk";
        /// `GFLADJ.REFCLK_LPM_SEL`.
        GFLADJ_REFCLK_LPM_SEL = 20, "snps,gfladj-refclk-lpm-sel-quirk";
        /// Allow speeds below SuperSpeed on cores before 2.20a.
        DIS_METASTABILITY = 21, "snps,dis_metastability_quirk";
        /// `GUCTL3.SPLITDISABLE` in host role.
        DIS_SPLIT = 22, "snps,dis-split-quirk";
        /// The LPM erratum: program `DCTL.NYET_THRES`.
        HAS_LPM_ERRATUM = 23, "snps,has-lpm-erratum";
        /// `utmi_l1_suspend_n` rather than `utmi_sleep_n` in `HIRD_THRES`.
        IS_UTMI_L1_SUSPEND = 24, "snps,is-utmi-l1-suspend";
        /// The isochronous Start Transfer workaround is disabled.
        DIS_START_TRANSFER = 25, "snps,dis-start-transfer-quirk";
        /// Host role: tell xHCI the core can do USB 3 LPM.
        USB3_LPM_CAPABLE = 26, "snps,usb3_lpm_capable";
        /// Host role: no USB 2 LPM.
        USB2_LPM_DISABLE = 27, "snps,usb2-lpm-disable";
        /// Device role: no USB 2 LPM.
        USB2_GADGET_LPM_DISABLE = 28, "snps,usb2-gadget-lpm-disable";
        /// `GUCTL1.RESUME_OPMODE_HS_HOST`.
        RESUME_HS_TERMINATIONS = 29, "snps,resume-hs-terminations";
        /// `GUSB2PHYCFG.ULPIEXTVBUSDRV`.
        ULPI_EXT_VBUS_DRV = 30, "snps,ulpi-ext-vbus-drv";
        /// DMA is done for the parent device (the PCI function).
        SYSDEV_IS_PARENT = 31, "linux,sysdev_is_parent";
        /// The role comes from a USB role switch (Type-C, extcon).
        USB_ROLE_SWITCH = 32, "usb-role-switch";
        /// The PHY does charger detection.
        PHY_CHARGER_DETECT = 33, "linux,phy_charger_detect";
        /// `GUSB2PHYCFG.XCVRDLY` (ULPI PHYs).
        ENABLE_USB2_TRANSCEIVER_DELAY = 34, "snps,enable_usb2_transceiver_delay";
        /// A cable notifier (extcon) gives the role.
        EXTCON = 35, "linux,extcon-name";
        /// Resize the TX FIFOs to the configuration's IN endpoints
        /// (`dwc3_gadget_resize_tx_fifos()`).
        TX_FIFO_RESIZE = 36, "tx-fifo-resize";
        /// Keep the core clock running even with clock-gating synthesis.
        DISABLE_CLK_GATING = 37, "snps,disable-clk-gating";
    }
}

/// `enum usb_dr_mode` (`dr_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DrMode {
    /// `USB_DR_MODE_UNKNOWN`: Linux takes OTG.
    Unknown,
    /// `USB_DR_MODE_HOST`.
    Host,
    /// `USB_DR_MODE_PERIPHERAL`.
    Peripheral,
    /// `USB_DR_MODE_OTG`: dual role, switched at run time.
    Otg,
}

/// `of_usb_get_phy_mode()` for the high-speed PHY (`phy_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HsPhyMode {
    /// Not given: keep the reset value.
    Unknown,
    /// `USBPHY_INTERFACE_MODE_UTMI`: 8-bit UTMI+.
    Utmi,
    /// `USBPHY_INTERFACE_MODE_UTMIW`: 16-bit UTMI+.
    Utmiw,
}

/// `snps,hsphy_interface`: which interface of a UTMI+ / ULPI core to use.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HsPhyInterface {
    /// Not given: rely on the reset value of `GUSB2PHYCFG.ULPI_UTMI`.
    Unspecified,
    /// `"utmi"`.
    Utmi,
    /// `"ulpi"`.
    Ulpi,
}

/// Validated `snps,incr-burst-type-adjustment`. Linux
/// `dwc3_set_incr_burst_type` selects the largest permitted INCRx
/// and also enables undefined-length bursts for a list of sizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IncrBurst(u8);

impl IncrBurst {
    /// Encode a maximum fixed burst length in beats and the
    /// undefined-length permission. Length one enables no fixed burst.
    #[must_use]
    pub const fn new(beats: u32, undefined: bool) -> Option<Self> {
        let fixed = match beats {
            1 => 0,
            4 => 2,
            8 => 4,
            16 => 8,
            32 => 16,
            64 => 32,
            128 => 64,
            256 => 128,
            _ => return None,
        };
        Some(Self(fixed | undefined as u8))
    }
    /// Parse a nonempty property, rejecting unknown lengths.
    #[must_use]
    pub fn from_sizes(beats: &[u32]) -> Option<Self> {
        let mut max = 0;
        for &size in beats {
            Self::new(size, false)?;
            max = max.max(size);
        }
        Self::new(max, beats.len() > 1)
    }
    /// GSBUSCFG0 bits 7 through 0.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.0
    }
}

/// The device properties of one integration (`dwc3_get_properties()`,
/// `dwc3_get_software_properties()`), with Linux's defaults in
/// [`Properties::LINUX`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Properties {
    /// The boolean properties.
    pub quirks: Quirks,
    /// `dr_mode`.
    pub dr_mode: DrMode,
    /// `role-switch-default-mode`: the role a role switch starts in
    /// (`Host` or anything else for peripheral).
    pub role_switch_default: DrMode,
    /// `maximum-speed` (`None` = unknown: derived from the PHY).
    pub maximum_speed: Option<Speed>,
    /// `maximum-ssp-rate`.
    pub max_ssp_rate: SspRate,
    /// `phy_type`.
    pub hsphy_mode: HsPhyMode,
    /// `snps,hsphy_interface`.
    pub hsphy_interface: HsPhyInterface,
    /// `snps,lpm-nyet-threshold` (default 0xf).
    pub lpm_nyet_threshold: u8,
    /// `snps,hird-threshold` (default 12).
    pub hird_threshold: u8,
    /// `snps,tx_de_emphasis` (default 1: -3.5 dB).
    pub tx_de_emphasis: u8,
    /// `snps,rx-thr-num-pkt`.
    pub rx_thr_num_pkt: u8,
    /// `snps,rx-max-burst`.
    pub rx_max_burst: u8,
    /// `snps,tx-thr-num-pkt`.
    pub tx_thr_num_pkt: u8,
    /// `snps,tx-max-burst`.
    pub tx_max_burst: u8,
    /// `snps,rx-thr-num-pkt-prd`.
    pub rx_thr_num_pkt_prd: u8,
    /// `snps,rx-max-burst-prd`.
    pub rx_max_burst_prd: u8,
    /// `snps,tx-thr-num-pkt-prd`.
    pub tx_thr_num_pkt_prd: u8,
    /// `snps,tx-max-burst-prd`.
    pub tx_max_burst_prd: u8,
    /// `snps,quirk-frame-length-adjustment` (0 = leave).
    pub fladj: u32,
    /// `snps,ref-clock-period-ns`, or the `ref` clock's period (0 = leave).
    pub ref_clk_period_ns: u32,
    /// The `ref` clock's rate in Hz when the caller knows it (takes
    /// precedence over [`ref_clk_period_ns`](Self::ref_clk_period_ns); 0 =
    /// unknown).
    pub ref_clk_hz: u32,
    /// The `suspend` clock's rate in Hz (0 = no suspend clock).
    pub susp_clk_hz: u32,
    /// `snps,gsbuscfg0-reqinfo` (`None` = `DWC3_GSBUSCFG0_REQINFO_UNSPECIFIED`).
    pub gsbuscfg0_reqinfo: Option<u16>,
    /// `num-hc-interrupters` (default 1, at most 8).
    pub num_hc_interrupters: u16,
    /// `snps,reserved-endpoints` as a bit per physical endpoint.
    pub reserved_endpoints: u32,
    /// `tx-fifo-max-num` (default 6): the most packets one IN endpoint's
    /// FIFO is sized for when resizing.
    pub tx_fifo_max_num: u8,
    /// Fixed TX RAM budget supplied by a wrapper in bytes. When nonzero
    /// and `TX_FIFO_RESIZE` is set, use the mobile fixed 1/3/6 packet
    /// sizing rule. Zero selects the synthesized RAM budget.
    pub tx_fifo_bytes: u32,
    /// `snps,incr-burst-type-adjustment`, or preserve the reset value.
    pub incr_burst: Option<IncrBurst>,
}

impl Properties {
    /// What `dwc3_get_properties()` uses when nothing is given.
    pub const LINUX: Self = Self {
        quirks: Quirks::NONE,
        dr_mode: DrMode::Unknown,
        role_switch_default: DrMode::Peripheral,
        maximum_speed: None,
        max_ssp_rate: SspRate::Unknown,
        hsphy_mode: HsPhyMode::Unknown,
        hsphy_interface: HsPhyInterface::Unspecified,
        lpm_nyet_threshold: 0xf,
        hird_threshold: 12,
        tx_de_emphasis: 1,
        rx_thr_num_pkt: 0,
        rx_max_burst: 0,
        tx_thr_num_pkt: 0,
        tx_max_burst: 0,
        rx_thr_num_pkt_prd: 0,
        rx_max_burst_prd: 0,
        tx_thr_num_pkt_prd: 0,
        tx_max_burst_prd: 0,
        fladj: 0,
        ref_clk_period_ns: 0,
        ref_clk_hz: 0,
        susp_clk_hz: 0,
        gsbuscfg0_reqinfo: None,
        num_hc_interrupters: 1,
        reserved_endpoints: 0,
        tx_fifo_max_num: 6,
        tx_fifo_bytes: 0,
        incr_burst: None,
    };

    /// `dwc3@a600000` of the OnePlus 15 (`infiniti-24831.dts`). Its
    /// `snps,ssp-u3-u0-quirk` is left out: only the vendor core of the 5.4
    /// kernels read it, the GKI core this phone runs does not.
    pub const SM8850: Self = Self {
        dr_mode: DrMode::Otg,
        maximum_speed: Some(Speed::Super),
        hird_threshold: 0,
        num_hc_interrupters: 3,
        ..Self::LINUX.with(Quirks(
            Quirks::USB2_GADGET_LPM_DISABLE.0
                | Quirks::USB2_LPM_DISABLE.0
                | Quirks::DISABLE_CLK_GATING.0
                | Quirks::HAS_LPM_ERRATUM.0
                | Quirks::IS_UTMI_L1_SUSPEND.0
                | Quirks::DIS_U1_ENTRY.0
                | Quirks::DIS_U2_ENTRY.0
                | Quirks::DIS_U2_SUSPHY.0
                | Quirks::DIS_U3_SUSPHY.0
                | Quirks::TX_FIFO_RESIZE.0
                | Quirks::USB_ROLE_SWITCH.0,
        ))
    };

    /// With these quirks added.
    #[must_use]
    pub const fn with(self, q: Quirks) -> Self {
        Self {
            quirks: self.quirks.with(q),
            ..self
        }
    }
    /// With `dr_mode` set.
    #[must_use]
    pub const fn dr_mode(self, dr_mode: DrMode) -> Self {
        Self { dr_mode, ..self }
    }
    /// Has quirk `q`?
    #[must_use]
    pub const fn has(&self, q: Quirks) -> bool {
        self.quirks.contains(q)
    }
}

/// What a PCI glue does besides handing over properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Board {
    /// The glue's name for the row (`dwc3_pci_intel_swnode`, ...).
    pub name: &'static str,
    /// The properties it adds.
    pub props: Properties,
    /// `has_dsm_for_pm`: runtime PM through the BXT `_DSM`
    /// (`PCI_INTEL_BXT_DSM_GUID`), the caller's ACPI to run.
    pub dsm_for_pm: bool,
    /// Baytrail: the ULPI reference clock may need enabling through BAR 1
    /// `GP_RWREG1` (`dwc3_byt_enable_ulpi_refclock()`), and the PHY's
    /// GPIOs raised: the caller's to do before attach.
    pub byt_ulpi_refclock: bool,
}

const fn board(name: &'static str, props: Properties) -> Board {
    Board {
        name,
        props,
        dsm_for_pm: false,
        byt_ulpi_refclock: false,
    }
}

const INTEL_PROPS: Properties = Properties::LINUX
    .dr_mode(DrMode::Peripheral)
    .with(Quirks::SYSDEV_IS_PARENT);

/// `dwc3_pci_intel_swnode`.
pub const INTEL: Board = board("dwc3_pci_intel_swnode", INTEL_PROPS);
/// `dwc3_pci_intel_swnode` on BXT, BXT-M and EHL (the `_DSM` for PM).
pub const INTEL_DSM: Board = Board {
    dsm_for_pm: true,
    ..INTEL
};
/// `dwc3_pci_intel_byt_swnode`.
pub const INTEL_BYT: Board = Board {
    byt_ulpi_refclock: true,
    ..board(
        "dwc3_pci_intel_byt_swnode",
        INTEL_PROPS.with(Quirks::DIS_U2_SUSPHY),
    )
};
/// `dwc3_pci_intel_phy_charger_detect_swnode` (Baytrail tablets with a
/// Crystal Cove PMIC: Linux picks it from DMI/ACPI, the caller's to know).
pub const INTEL_PHY_CHARGER_DETECT: Board = Board {
    byt_ulpi_refclock: true,
    ..board(
        "dwc3_pci_intel_phy_charger_detect_swnode",
        INTEL_PROPS.with(Quirks(
            Quirks::DIS_U2_SUSPHY.0 | Quirks::PHY_CHARGER_DETECT.0,
        )),
    )
};
/// `dwc3_pci_mrfld_reserved_endpoints`: `{ 3, 16, 17 }` (tracing).
pub const MRFLD_RESERVED_ENDPOINTS: u32 = (1 << 3) | (1 << 16) | (1 << 17);
/// `dwc3_pci_intel_mrfld_swnode` (`linux,extcon-name` is the caller's).
pub const INTEL_MRFLD: Board = board(
    "dwc3_pci_intel_mrfld_swnode",
    Properties {
        reserved_endpoints: MRFLD_RESERVED_ENDPOINTS,
        ..Properties::LINUX.dr_mode(DrMode::Otg).with(Quirks(
            Quirks::DIS_U3_SUSPHY.0
                | Quirks::DIS_U2_SUSPHY.0
                | Quirks::USB2_GADGET_LPM_DISABLE.0
                | Quirks::SYSDEV_IS_PARENT.0,
        ))
    },
);
/// `dwc3_pci_amd_swnode` (AMD NL).
pub const AMD: Board = board(
    "dwc3_pci_amd_swnode",
    Properties {
        lpm_nyet_threshold: 0xf,
        tx_de_emphasis: 1,
        ..Properties::LINUX.with(Quirks(
            Quirks::HAS_LPM_ERRATUM.0
                | Quirks::U2EXIT_LFPS.0
                | Quirks::U2SS_INP3.0
                | Quirks::REQ_P1P2P3.0
                | Quirks::DEL_P1P2P3.0
                | Quirks::DEL_PHY_POWER_CHG.0
                | Quirks::LFPS_FILTER.0
                | Quirks::RX_DETECT_POLL.0
                | Quirks::TX_DE_EMPHASIS.0
                | Quirks::DISABLE_SCRAMBLE.0
                | Quirks::DIS_U3_SUSPHY.0
                | Quirks::DIS_U2_SUSPHY.0
                | Quirks::SYSDEV_IS_PARENT.0,
        ))
    },
);
/// `dwc3_pci_amd_mr_swnode` (AMD Mendocino: a role switch that starts
/// as host).
pub const AMD_MR: Board = board(
    "dwc3_pci_amd_mr_swnode",
    Properties {
        role_switch_default: DrMode::Host,
        ..Properties::LINUX.dr_mode(DrMode::Otg).with(Quirks(
            Quirks::USB_ROLE_SWITCH.0 | Quirks::SYSDEV_IS_PARENT.0,
        ))
    },
);
/// `dwc3_haps_swnode` (Synopsys HAPS FPGA prototyping boards).
pub const HAPS: Board = board(
    "dwc3_haps_swnode",
    Properties::LINUX.with(Quirks(
        Quirks::USB3_LPM_CAPABLE.0
            | Quirks::HAS_LPM_ERRATUM.0
            | Quirks::DIS_ENBLSLPM.0
            | Quirks::SYSDEV_IS_PARENT.0,
    )),
);

/// `PCI_VENDOR_ID_SYNOPSYS`.
pub const VENDOR_SYNOPSYS: u16 = 0x16c3;
/// `PCI_DEVICE_ID_AMD_NL_USB`.
pub const DEVICE_AMD_NL_USB: u16 = 0x7912;
/// `PCI_DEVICE_ID_AMD_MR`.
pub const DEVICE_AMD_MR: u16 = 0x163a;
/// `PCI_DEVICE_ID_INTEL_BYT`.
pub const DEVICE_INTEL_BYT: u16 = 0x0f37;
/// `PCI_DEVICE_ID_INTEL_TGL` (a common one, used in tests).
pub const DEVICE_INTEL_TGL: u16 = 0x9a15;
/// `PCI_DEVICE_ID_SYNOPSYS_HAPSUSB3`.
pub const DEVICE_HAPSUSB3: u16 = 0xabcd;

/// `dwc3_pci_id_table` (`dwc3-pci.c`), Intel rows: device id → board, in
/// Linux's order. Every row is `PCI_DEVICE_DATA` (any subsystem, any class).
pub const INTEL_TABLE: &[(u16, Board)] = &[
    (0x02ee, INTEL),       // CMLLP
    (0x06ee, INTEL),       // CMLH
    (0x0aaa, INTEL_DSM),   // BXT
    (0x0f37, INTEL_BYT),   // BYT
    (0x119e, INTEL_MRFLD), // MRFLD
    (0x1aaa, INTEL_DSM),   // BXT_M
    (0x22b7, INTEL),       // BSW
    (0x31aa, INTEL),       // GLK
    (0x34ee, INTEL),       // ICLLP
    (0x43ee, INTEL),       // TGPH
    (0x460e, INTEL),       // ADL
    (0x465e, INTEL),       // ADLN
    (0x4b7e, INTEL_DSM),   // EHL
    (0x4d7e, INTEL),       // WCL
    (0x4dee, INTEL),       // JSP
    (0x51ee, INTEL),       // ADL_PCH
    (0x54ee, INTEL),       // ADLN_PCH
    (0x5aaa, INTEL),       // APL
    (0x6e6f, INTEL),       // NVLS_PCH
    (0x777e, INTEL),       // ARLH_PCH
    (0x7a61, INTEL),       // RPLS
    (0x7e7e, INTEL),       // MTL
    (0x7ae1, INTEL),       // ADLS
    (0x7eb1, INTEL),       // MTLM
    (0x7ec1, INTEL),       // MTLP
    (0x7f6f, INTEL),       // MTLS
    (0x9a15, INTEL),       // TGL
    (0x9d30, INTEL),       // SPTLP
    (0x9dee, INTEL),       // CNPLP
    (0xa0ee, INTEL),       // TGPLP
    (0xa130, INTEL),       // SPTH
    (0xa2b0, INTEL),       // KBP
    (0xa36e, INTEL),       // CNPH
    (0xa3b0, INTEL),       // CNPV
    (0xa70e, INTEL),       // RPL
    (0xd37f, INTEL),       // NVLH
    (0xe332, INTEL),       // PTLH
    (0xe37e, INTEL),       // PTLH_PCH
    (0xe432, INTEL),       // PTLU
    (0xe47e, INTEL),       // PTLU_PCH
];

/// `PCI_CLASS_SERIAL_USB`: the class the first HAPS row insists on.
pub const CLASS_SERIAL_USB: u32 = 0x0c03;

/// `pci_match_id(dwc3_pci_id_table)` and `dwc3_haps_id_table`: the board
/// Linux binds `key` with, if any.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    let d = key.id.device;
    match key.id.vendor {
        vendor::INTEL => INTEL_TABLE.iter().find(|(id, _)| *id == d).map(|&(_, b)| b),
        vendor::AMD => match d {
            DEVICE_AMD_NL_USB => Some(AMD),
            DEVICE_AMD_MR => Some(AMD_MR),
            _ => None,
        },
        VENDOR_SYNOPSYS => match d {
            // "specifically use class type USB to prevent incorrect driver
            // matching" (i.MX6QP/i.MX7D PCIe controllers share the id).
            DEVICE_HAPSUSB3 if key.class >> 8 == CLASS_SERIAL_USB => Some(HAPS),
            0xabce | 0xabcf => Some(HAPS),
            _ => None,
        },
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::pci::PciId;

    fn key(v: u16, d: u16) -> PciKey {
        PciKey::new(PciId::new(v, d))
    }

    #[test]
    fn table() {
        assert_eq!(INTEL_TABLE.len(), 40);
        for (i, (a, _)) in INTEL_TABLE.iter().enumerate() {
            assert!(INTEL_TABLE[i + 1..].iter().all(|(b, _)| a != b), "{a:#x}");
        }
        let b = board_for(key(vendor::INTEL, DEVICE_INTEL_TGL)).unwrap();
        assert_eq!(b.props.dr_mode, DrMode::Peripheral);
        assert!(b.props.has(Quirks::SYSDEV_IS_PARENT));
        assert!(board_for(key(vendor::INTEL, 0x0aaa)).unwrap().dsm_for_pm);
        let byt = board_for(key(vendor::INTEL, DEVICE_INTEL_BYT)).unwrap();
        assert!(byt.byt_ulpi_refclock && byt.props.has(Quirks::DIS_U2_SUSPHY));
        let mr = board_for(key(vendor::INTEL, 0x119e)).unwrap();
        assert_eq!(mr.props.reserved_endpoints, MRFLD_RESERVED_ENDPOINTS);
        let amd = board_for(key(vendor::AMD, DEVICE_AMD_NL_USB)).unwrap();
        assert!(amd.props.has(Quirks::DISABLE_SCRAMBLE) && amd.props.has(Quirks::TX_DE_EMPHASIS));
        let amr = board_for(key(vendor::AMD, DEVICE_AMD_MR)).unwrap();
        assert_eq!(
            (amr.props.dr_mode, amr.props.role_switch_default),
            (DrMode::Otg, DrMode::Host)
        );
        assert_eq!(board_for(key(vendor::INTEL, 0x1234)), None);
        // HAPS USB3: only with the USB class.
        assert_eq!(board_for(key(VENDOR_SYNOPSYS, DEVICE_HAPSUSB3)), None);
        assert_eq!(
            board_for(key(VENDOR_SYNOPSYS, DEVICE_HAPSUSB3).with_class(0x0c_03fe)),
            Some(HAPS)
        );
        assert_eq!(board_for(key(VENDOR_SYNOPSYS, 0xabcf)), Some(HAPS));
    }

    #[test]
    fn defaults() {
        let p = Properties::LINUX;
        assert_eq!(
            (p.lpm_nyet_threshold, p.hird_threshold, p.tx_de_emphasis),
            (0xf, 12, 1)
        );
        assert_eq!(p.num_hc_interrupters, 1);
    }
}
