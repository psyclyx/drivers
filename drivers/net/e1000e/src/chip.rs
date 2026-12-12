//! Per-version information: one row per `enum e1000_mac_type`.
//!
//! Linux decides most MAC-type-dependent behaviour with `switch
//! (hw->mac.type)` ladders spread over `82571.c`, `ich8lan.c`, `mac.c`,
//! `phy.c` and `netdev.c`. Here each of those decisions is a *column* of
//! one const table, named after the behaviour it selects, and code reads
//! `chip.<column>` (`docs/cohesion-pass-4.md` D8.3d). Where the sequences
//! really differ, the column is an enum and there is one function per
//! variant; nothing matches on the MAC type itself.
//!
//! The generational gates Linux writes as `hw->mac.type >= e1000_pch_lpt`
//! inside PCH-only workarounds stay as comparisons on [`MacType`] (it keeps
//! Linux's order): they are a property of the silicon generation, not a
//! ladder.

use crate::phy::{Access, CfgDone, ResetBlock};
use crate::quirks::{Family, MacType, PhyType};
use crate::regs;
use crate::sem::Protocol;

/// What the 82571 family does to the inter-port `SMBI` lock at first use
/// (`e1000_init_mac_params_82571()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmbiInit {
    /// Not this family.
    None,
    /// Clear it once per card: the first port takes `SWSM2.LOCK` (82571/82572).
    SharedLock,
    /// Always clear it (single-port parts).
    Always,
}

/// How the PHY id is obtained (`e1000_init_phy_params_82571()`'s "Verify
/// phy id" switch, `e1000_get_phy_id_82571()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyIdRead {
    /// Take `IGP01E1000_I_PHY_ID` on faith ("firmware may still be
    /// configuring the PHY", 82571/82572).
    AssumeIgp,
    /// The generic two-register read (82573, ICH).
    Generic,
    /// The BM read with the full revision word (82574/82583).
    Bm,
}

/// What follows `EECD.AUTO_RD` after the 82571-family MAC reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfterAutoRead {
    /// Clear `EECD.REQ`/`GNT` (82571/82572: "REQ and GNT bits need to be
    /// cleared when using AUTO_RD to access the EEPROM").
    ClearGrant,
    /// `msleep(25)` (82573-class).
    Settle,
}

/// How NVM words are read (`nvm.ops.read`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvmPath {
    /// `e1000e_read_nvm_eerd()`.
    Eerd,
    /// `e1000_read_nvm_ich8lan()` / `_spt()`: the flash, through the
    /// shadow RAM.
    IchFlash,
}

/// Which statistics read plan a family has (`clear_hw_cntrs`,
/// `e1000e_update_stats()`): a key into [`stats::Plan`](crate::stats::Plan)'s rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stats {
    /// 82571/82572/82573/80003ES2LAN (`e1000_clear_hw_cntrs_82571()`).
    I82571,
    /// 82574/82583: as [`I82571`](Self::I82571) without `TNCRS` in the update.
    I82574,
    /// ICH8/9/10 (`e1000_clear_hw_cntrs_ich8lan()`).
    Ich8lan,
    /// PCH/PCH2: collision counters from the PHY (`FLAG2_HAS_PHY_STATS`).
    Pch,
    /// PCH-LPT and later: plus the packet buffer ECC counts.
    PchLpt,
}

impl Stats {
    /// The family's read plan.
    #[must_use]
    pub const fn plan(self) -> crate::stats::Plan {
        use crate::stats::Plan;
        match self {
            Self::I82571 => Plan::I82571,
            Self::I82574 => Plan::I82574,
            Self::Ich8lan => Plan::ICH,
            Self::Pch => Plan::PCH,
            Self::PchLpt => Plan::PCH_LPT,
        }
    }
}

/// The reserved ID LED words and the default that replaces them
/// (`valid_led_default` per family).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LedDefault {
    /// `e1000_valid_led_default_82571()` on 82573-class parts: `0xF746`
    /// is reserved.
    I82573,
    /// `e1000_valid_led_default_ich8lan()`.
    Ich8lan,
    /// `e1000e_valid_led_default()`.
    Generic,
}

/// How to tell whether manageability firmware owns the PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MngMode {
    /// `e1000e_check_mng_mode_generic()`: `FWSM.MODE == IAMT`.
    Fwsm,
    /// `e1000_check_mng_mode_82574()`: the NVM's `INIT_CONTROL2` word.
    Nvm82574,
    /// `e1000_check_mng_mode_ich8lan()` / `_pchlan()`.
    Ich,
}

/// How D0 low-power link-up is switched (`phy.ops.set_d0_lplu_state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum D0Lplu {
    /// `e1000_set_d0_lplu_state_82571()`: IGP PHY power management register.
    Igp,
    /// `e1000_set_d0_lplu_state_82574()`: `POEMB.D0LPLU`.
    Poemb,
    /// `e1000_set_d0_lplu_state_ich8lan()`: `PHY_CTRL`.
    IchPhyCtrl,
    /// `e1000_set_lplu_state_pchlan()`: the OEM bits.
    PchOem,
}

/// Which flow-control watermark rule `e1000e_reset()` applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FcProfile {
    /// The generic rule: the lower of 90% of the Rx FIFO and the FIFO
    /// minus one frame.
    Generic,
    /// ICH9/ICH10: fixed marks and a 14 KiB Rx allocation with jumbos.
    Ich9,
    /// PCH (82577/82578): fixed marks, refresh 0x1000.
    Pch,
    /// PCH2 and later: fixed marks, refresh and pause 0xFFFF.
    Pch2,
}

/// How a receive address is written (`mac.ops.rar_set`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RarWrite {
    /// `e1000e_rar_set_generic()`.
    Generic,
    /// `e1000_rar_set_pch2lan()`: the shared RARs go through `SHRA`.
    Pch2,
    /// `e1000_rar_set_pch_lpt()`: `SHRA` with the `FWSM.WLOCK_MAC` limit.
    PchLpt,
}

/// Which of Linux's two PCH PHY workaround sets applies: the `_hv_`
/// functions for the 82577/82578 (PCH) and the `_lv_` ones for the 82579
/// (PCH2): after a PHY reset (`e1000_post_phy_reset_ich8lan()`), the K1
/// workarounds on link change and the OEM-bit and half-duplex fixups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PchPhy {
    /// Neither (ICH, and PCH-LPT and later).
    None,
    /// 82577/82578: `e1000_hv_phy_workarounds_ich8lan()`,
    /// `e1000_k1_gig_workaround_hv()`.
    Hv,
    /// 82579: `e1000_lv_phy_workarounds_ich8lan()`, `e1000_k1_workaround_lv()`.
    Lv,
}

impl PchPhy {
    /// Either set (Linux's "PCHx parts").
    #[must_use]
    pub const fn any(self) -> bool {
        !matches!(self, Self::None)
    }
}

/// The software LCD configuration mask (`e1000_sw_lcd_config_ich8lan()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LcdConfig {
    /// No software configuration.
    None,
    /// ICH8 with an IGP3 PHY: the mask depends on the device id.
    Ich8,
    /// PCH and later: `FEXTNVM_SW_CONFIG_ICH8M`.
    Pch,
}

/// One MAC type's behaviour, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// The MAC type this row describes.
    pub mac: MacType,
    /// Which reset/init/link sequence it runs (one function per variant).
    pub family: Family,
    /// PHY type assumed before the id is read.
    pub phy: PhyType,
    /// PHY register access scheme.
    pub phy_access: Access,
    /// How firmware signals a PHY reset block.
    pub reset_block: ResetBlock,
    /// How to wait for PHY configuration after reset.
    pub cfg_done: CfgDone,
    /// How the PHY id is read.
    pub phy_id: PhyIdRead,
    /// The PHY id the 82571 family verifies (`e1000_init_phy_params_82571()`);
    /// 0 where the id selects the PHY type instead.
    pub phy_id_expected: u32,
    /// MDIC retries after a failed transaction (`phy->retry_count`: 2 on
    /// MTP/PTP, Linux "Perform retry on PHY transaction...").
    pub mdic_retries: u32,
    /// Pause after every MDIC transaction (82579: "to avoid reading
    /// duplicate data in the next MDIC transaction", `udelay(100)`).
    pub mdic_gap: bool,
    /// The semaphore guarding the PHY (`phy.ops.acquire`).
    pub phy_lock: Protocol,
    /// The semaphore guarding the NVM (`nvm.ops.acquire`).
    pub nvm_lock: Protocol,
    /// Does NVM access also need `EECD.REQ`/`GNT`?
    pub nvm_grant: bool,
    /// How NVM words are read.
    pub nvm_path: NvmPath,
    /// Can the NVM be a hardware-updated flash (`EECD[16:15] == 3`)?
    pub nvm_flash_hw: bool,
    /// Take `MDIO_SW_OWNERSHIP` around the MAC reset ("Ownership defaults
    /// to firmware after a reset", 82573-class).
    pub mdio_owned_reset: bool,
    /// What first use does to `SWSM.SMBI`.
    pub smbi_init: SmbiInit,
    /// What follows `EECD.AUTO_RD` after the MAC reset (82571 family).
    pub after_auto_read: AfterAutoRead,
    /// Multicast table words (`mac->mta_reg_count`).
    pub mta_regs: u16,
    /// Receive address registers (`mac->rar_entry_count`).
    pub rar_entries: u16,
    /// How receive addresses are written.
    pub rar_write: RarWrite,
    /// Family statistics registers.
    pub stats: Stats,
    /// ID LED defaults.
    pub led_default: LedDefault,
    /// How manageability mode is detected.
    pub mng_mode: MngMode,
    /// How D0 LPLU is switched.
    pub d0_lplu: D0Lplu,
    /// The flow-control watermark rule.
    pub fc: FcProfile,
    /// No NVM flow-control word: default to full (`e1000_setup_link_82571()`
    /// on 82573-class parts).
    pub fc_default_full: bool,
    /// `TARC(0)` bits set at init (`e1000_initialize_hw_bits_82571()`).
    pub tarc0_init: u32,
    /// `TARC(1)` errata bits at init (82571/82572).
    pub tarc1_errata: bool,
    /// Clear `CTRL` bit 29 and set `CTRL_EXT` bit 22 at init (82573-class).
    pub ctrl_bits_82573: bool,
    /// Disable DMA dynamic clock gating (82571/82572 errata).
    pub no_dma_dyn_clk: bool,
    /// Write `SCTL` out of SerDes loopback before link setup (82571/82572:
    /// "there is no form of reset to take the adapter out of that mode").
    pub serdes_loopback_off: bool,
    /// Disable IPv6 extension header parsing in `RFCTL` (malformed headers
    /// hang the Rx, 82571..82573).
    pub no_ipv6_ext: bool,
    /// `GCR` bit 22 and the `GCR2` ASPM errata bit (82574/82583).
    pub gcr_errata: bool,
    /// Set `GCR.L1_ACT_WITHOUT_L0S_RX` instead of programming `TXDCTL(1)`
    /// (82573-class, `e1000_init_hw_82571()`).
    pub l1_without_l0s: bool,
    /// Keep a copy of a locally administered address in the last RAR
    /// (82571, `e1000e_set_laa_state_82571()`) and look for an alternate
    /// address in the NVM.
    pub laa_copy: bool,
    /// The manageability VLAN survives `clear_vfta` (82573-class).
    pub keep_mng_vlan: bool,
    /// `ICR` bit 22 is `ECCER`, not `TXQ0` (PCH-LPT and later).
    pub icr_ecc: bool,
    /// The PCH PHY workaround set.
    pub pch_phy: PchPhy,
    /// Unmanaged 82579: hardware's automatic PHY configuration is gated
    /// around resets (`EXTCNF_CTRL.GATE_PHY_CFG`,
    /// `e1000_gate_hw_phy_config_ich8lan()`).
    pub gates_phy_config: bool,
    /// The Kumeran lock-loss workaround at gigabit on IGP3
    /// (`e1000_kmrn_lock_loss_workaround_ich8lan()`, ICH8).
    pub kmrn_lock_loss: bool,
    /// The IGP3 gig speed drop workaround on LPLU and power-down
    /// (`e1000e_gig_downshift_workaround_ich8lan()`, ICH8).
    pub gig_downshift: bool,
    /// "Workaround for ICH8 bit corruption issue in FIFO memory": `PBA` 8K,
    /// `PBS` 16K at reset.
    pub fifo_corruption: bool,
    /// Clear `STATUS` bit 31 at init (`e1000_initialize_hw_bits_ich8lan()`,
    /// ICH8).
    pub clear_status_bit31: bool,
    /// The PCIe no-snoop bits have the opposite polarity: snoop is
    /// `PCIE_NO_SNOOP_ALL` (ICH8).
    pub no_snoop_inverted: bool,
    /// The valid NVM bank is `EECD.SEC1VAL`, when it is valid
    /// (`e1000_valid_nvm_bank_detect_ich8lan()`, ICH8/ICH9).
    pub bank_in_eecd: bool,
    /// Write `CRC_OFFSET` at reset so noise is a CRC error, not a bad packet
    /// (PCH).
    pub crc_offset_noise: bool,
    /// Tx flow control hangs the hardware: default to Rx pause only (PCH,
    /// `e1000_setup_link_ich8lan()`).
    pub tx_pause_hang: bool,
    /// Set the PHY config counter to 50 ms in `FEXTNVM3` at reset (PCH2).
    pub phy_cfg_counter_50ms: bool,
    /// The EMI register holding the Rx configuration the 10/100 link
    /// workaround writes (`e1000_k1_gig_workaround`… in
    /// `e1000_check_for_copper_link_ich8lan()`): `I82579_RX_CONFIG` or
    /// `I217_RX_CONFIG`.
    pub emi_rx_config: u16,
    /// `I217_PLL_CLOCK_GATE` at gigabit (`0x1D5` on MTP/PTP, `0xFA` before).
    pub pll_gate_1000: u16,
    /// The `FEXTNVM6` K1-off workaround on link change (SPT only).
    pub k1_off_workaround: bool,
    /// The SPT/KBL Tx data corruption errata in `e1000_configure_tx()`
    /// (`IOSFPC`, `TARC(0)` multi-queue request bits).
    pub tx_corruption_errata: bool,
    /// An uninitialised NVM checksum word is accepted ("Uninitialized NVM
    /// Checksum on TGP platform - ignoring").
    pub accept_uninit_checksum: bool,
    /// MSI-X sets `RFCTL.ACK_DIS` (`e1000_configure_msix()`, 82574).
    pub msix_ack_dis: bool,
    /// Software LCD configuration.
    pub lcd_config: LcdConfig,
}

impl Chip {
    /// The row for `mac`.
    #[inline]
    #[must_use]
    pub const fn of(mac: MacType) -> Self {
        CHIPS[mac as usize]
    }
}

/// A row of the 82571 family with everything not listed off.
const fn lan(mac: MacType) -> Chip {
    Chip {
        mac,
        family: Family::I82571,
        phy: PhyType::Igp2,
        phy_access: Access::Igp,
        reset_block: ResetBlock::Manc,
        cfg_done: CfgDone::Delay,
        phy_id: PhyIdRead::Generic,
        phy_id_expected: 0,
        mdic_retries: 0,
        mdic_gap: false,
        phy_lock: Protocol::Swsm,
        nvm_lock: Protocol::Swsm,
        nvm_grant: true,
        nvm_path: NvmPath::Eerd,
        nvm_flash_hw: false,
        mdio_owned_reset: false,
        smbi_init: SmbiInit::Always,
        after_auto_read: AfterAutoRead::Settle,
        mta_regs: 128,
        rar_entries: regs::RAR_ENTRIES as u16,
        rar_write: RarWrite::Generic,
        stats: Stats::I82571,
        led_default: LedDefault::Generic,
        mng_mode: MngMode::Fwsm,
        d0_lplu: D0Lplu::Igp,
        fc: FcProfile::Generic,
        fc_default_full: false,
        tarc0_init: 0,
        tarc1_errata: false,
        ctrl_bits_82573: false,
        no_dma_dyn_clk: false,
        serdes_loopback_off: false,
        no_ipv6_ext: false,
        gcr_errata: false,
        l1_without_l0s: false,
        laa_copy: false,
        keep_mng_vlan: false,
        icr_ecc: false,
        pch_phy: PchPhy::None,
        gates_phy_config: false,
        kmrn_lock_loss: false,
        gig_downshift: false,
        fifo_corruption: false,
        clear_status_bit31: false,
        no_snoop_inverted: false,
        bank_in_eecd: false,
        crc_offset_noise: false,
        tx_pause_hang: false,
        phy_cfg_counter_50ms: false,
        emi_rx_config: crate::phy::reg::I217_RX_CONFIG,
        pll_gate_1000: 0xFA,
        k1_off_workaround: false,
        tx_corruption_errata: false,
        accept_uninit_checksum: false,
        msix_ack_dis: false,
        lcd_config: LcdConfig::None,
    }
}

/// 82571/82572.
const fn i8257x(mac: MacType) -> Chip {
    Chip {
        phy_id: PhyIdRead::AssumeIgp,
        phy_id_expected: crate::phy::id::IGP01E1000_I,
        serdes_loopback_off: true,
        cfg_done: CfgDone::Eemngctl,
        smbi_init: SmbiInit::SharedLock,
        after_auto_read: AfterAutoRead::ClearGrant,
        tarc0_init: (1 << 23) | (1 << 24) | (1 << 25) | (1 << 26),
        tarc1_errata: true,
        no_dma_dyn_clk: true,
        no_ipv6_ext: true,
        laa_copy: matches!(mac, MacType::I82571),
        ..lan(mac)
    }
}

/// 82573/82574/82583: MDIO ownership around reset, flash-capable NVM, no
/// NVM flow-control word.
const fn i82573_class(mac: MacType) -> Chip {
    Chip {
        phy: PhyType::M88,
        phy_access: Access::M88,
        phy_id_expected: crate::phy::id::M88E1111_I,
        mdio_owned_reset: true,
        nvm_flash_hw: true,
        nvm_grant: false,
        led_default: LedDefault::I82573,
        fc_default_full: true,
        ctrl_bits_82573: true,
        l1_without_l0s: true,
        keep_mng_vlan: true,
        no_ipv6_ext: true,
        ..lan(mac)
    }
}

/// 82574/82583: BM PHY, MDIO ownership for PHY and NVM.
const fn i82574_class(mac: MacType) -> Chip {
    Chip {
        phy: PhyType::Bm,
        phy_access: Access::Bm2,
        phy_id: PhyIdRead::Bm,
        phy_id_expected: crate::phy::id::BME1000_E_R2,
        phy_lock: Protocol::MdioOwnership,
        nvm_lock: Protocol::MdioOwnership,
        nvm_grant: true,
        mng_mode: MngMode::Nvm82574,
        d0_lplu: D0Lplu::Poemb,
        tarc0_init: 1 << 26,
        gcr_errata: true,
        msix_ack_dis: matches!(mac, MacType::I82574),
        stats: Stats::I82574,
        no_ipv6_ext: false,
        ..i82573_class(mac)
    }
}

/// ICH8/9/10 and PCH: everything through `ich8lan.c`.
const fn ich(mac: MacType, rar_entries: usize) -> Chip {
    let pch = (mac as u8) >= (MacType::Pchlan as u8);
    let lpt = (mac as u8) >= (MacType::PchLpt as u8);
    let ich8 = matches!(mac, MacType::Ich8lan);
    Chip {
        family: Family::Ich8lan,
        phy: PhyType::Unknown,
        phy_access: if pch { Access::Hv } else { Access::Igp },
        reset_block: ResetBlock::FwsmRspciphy,
        cfg_done: CfgDone::Ich8lan,
        mdic_retries: if matches!(mac, MacType::PchMtp | MacType::PchPtp) {
            2
        } else {
            0
        },
        mdic_gap: matches!(mac, MacType::Pch2lan),
        phy_lock: Protocol::SwFlag,
        nvm_lock: Protocol::None,
        nvm_grant: false,
        nvm_path: NvmPath::IchFlash,
        smbi_init: SmbiInit::None,
        mta_regs: 32,
        rar_entries: rar_entries as u16,
        rar_write: match mac {
            MacType::Pch2lan => RarWrite::Pch2,
            _ if lpt => RarWrite::PchLpt,
            _ => RarWrite::Generic,
        },
        stats: if lpt {
            Stats::PchLpt
        } else if pch {
            Stats::Pch
        } else {
            Stats::Ich8lan
        },
        led_default: LedDefault::Ich8lan,
        mng_mode: MngMode::Ich,
        d0_lplu: if pch {
            D0Lplu::PchOem
        } else {
            D0Lplu::IchPhyCtrl
        },
        fc: match mac {
            MacType::Ich8lan => FcProfile::Generic,
            MacType::Ich9lan | MacType::Ich10lan => FcProfile::Ich9,
            MacType::Pchlan => FcProfile::Pch,
            _ => FcProfile::Pch2,
        },
        icr_ecc: lpt,
        gates_phy_config: matches!(mac, MacType::Pch2lan),
        kmrn_lock_loss: ich8,
        gig_downshift: ich8,
        fifo_corruption: ich8,
        clear_status_bit31: ich8,
        no_snoop_inverted: ich8,
        no_ipv6_ext: ich8,
        bank_in_eecd: matches!(mac, MacType::Ich8lan | MacType::Ich9lan),
        crc_offset_noise: matches!(mac, MacType::Pchlan),
        tx_pause_hang: matches!(mac, MacType::Pchlan),
        phy_cfg_counter_50ms: matches!(mac, MacType::Pch2lan),
        emi_rx_config: if matches!(mac, MacType::Pch2lan) {
            crate::phy::reg::I82579_RX_CONFIG
        } else {
            crate::phy::reg::I217_RX_CONFIG
        },
        pll_gate_1000: if matches!(mac, MacType::PchMtp | MacType::PchPtp) {
            0x1D5
        } else {
            0xFA
        },
        k1_off_workaround: matches!(mac, MacType::PchSpt),
        tx_corruption_errata: matches!(mac, MacType::PchSpt),
        accept_uninit_checksum: matches!(mac, MacType::PchTgp),
        // e1000_initialize_hw_bits_ich8lan(): TARC(0) bits 23, 24, 26, 27,
        // and 28, 29 on ICH8.
        tarc0_init: (1 << 23)
            | (1 << 24)
            | (1 << 26)
            | (1 << 27)
            | if ich8 { (1 << 28) | (1 << 29) } else { 0 },
        pch_phy: match mac {
            MacType::Pchlan => PchPhy::Hv,
            MacType::Pch2lan => PchPhy::Lv,
            _ => PchPhy::None,
        },
        lcd_config: match mac {
            MacType::Ich8lan => LcdConfig::Ich8,
            _ if pch => LcdConfig::Pch,
            _ => LcdConfig::None,
        },
        ..lan(mac)
    }
}

/// The table, indexed by `MacType as usize` (Linux's order).
pub const CHIPS: [Chip; 20] = [
    i8257x(MacType::I82571),
    i8257x(MacType::I82572),
    i82573_class(MacType::I82573),
    i82574_class(MacType::I82574),
    i82574_class(MacType::I82583),
    Chip {
        family: Family::Es2lan,
        phy: PhyType::Gg82563,
        ..lan(MacType::I80003es2lan)
    },
    ich(MacType::Ich8lan, regs::ICH_RAR_ENTRIES - 1),
    ich(MacType::Ich9lan, regs::ICH_RAR_ENTRIES),
    ich(MacType::Ich10lan, regs::ICH_RAR_ENTRIES),
    ich(MacType::Pchlan, regs::ICH_RAR_ENTRIES),
    ich(MacType::Pch2lan, regs::PCH2_RAR_ENTRIES),
    ich(MacType::PchLpt, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchSpt, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchCnp, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchTgp, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchAdp, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchMtp, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchLnp, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchPtp, regs::PCH_LPT_RAR_ENTRIES),
    ich(MacType::PchNvp, regs::PCH_LPT_RAR_ENTRIES),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_are_indexed_by_mac_type() {
        for (i, c) in CHIPS.iter().enumerate() {
            assert_eq!(c.mac as usize, i);
        }
    }

    #[test]
    fn rows_match_linux_init_params() {
        let c = Chip::of(MacType::I82574);
        assert_eq!(
            (c.phy, c.phy_access, c.phy_lock),
            (PhyType::Bm, Access::Bm2, Protocol::MdioOwnership)
        );
        assert!(c.mdio_owned_reset && c.gcr_errata && c.nvm_grant && !c.no_ipv6_ext);
        assert_eq!(c.tarc0_init, 1 << 26);
        let c = Chip::of(MacType::I82573);
        assert!(!c.nvm_grant && c.no_ipv6_ext && c.fc_default_full);
        let c = Chip::of(MacType::I82571);
        assert!(c.laa_copy && c.tarc1_errata && c.smbi_init == SmbiInit::SharedLock);
        assert!(!Chip::of(MacType::I82572).laa_copy);
        let c = Chip::of(MacType::PchLpt);
        assert_eq!(
            (c.mta_regs, c.rar_write, c.fc),
            (32, RarWrite::PchLpt, FcProfile::Pch2)
        );
        assert!(c.icr_ecc && c.d0_lplu == D0Lplu::PchOem);
        assert_eq!(
            Chip::of(MacType::Ich8lan).rar_entries as usize,
            regs::ICH_RAR_ENTRIES - 1
        );
        assert_eq!(Chip::of(MacType::PchMtp).mdic_retries, 2);
        assert_eq!(Chip::of(MacType::Pch2lan).pch_phy, PchPhy::Lv);
    }
}
