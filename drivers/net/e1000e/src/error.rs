//! Everything that can go wrong, as data (`hw::errors!`).
//!
//! Linux reports failures as negative `E1000_ERR_*` codes and mostly logs
//! and carries on; the policy lives in `e1000e_reset()`, the watchdog and
//! `e1000_reset_task()`. Here every failure is a value the caller sees, so
//! it can decide between retrying, resetting and giving up.
//! [`Error::kind`](hw::Error::kind) classifies it the way every driver in
//! the workspace does.

use core::fmt;

use hw::RingError;

use crate::quirks::PhyType;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `MDIC.READY` after an MDI transaction.
        MdicReady => "MDIC.READY (MDI transaction)",
        /// `EERD.DONE`.
        EerdDone => "EERD.DONE (NVM read)",
        /// `EEWR.DONE`.
        EewrDone => "EEWR.DONE (NVM write)",
        /// The `SW_FW_SYNC` resource to be free (80003ES2LAN; shared protocol).
        SwFwSync => "the SW_FW_SYNC resource to be free",
        /// `EECD.GNT` after `EECD.REQ` (`e1000e_acquire_nvm()`).
        NvmGrant => "EECD.GNT (NVM grant)",
        /// `STATUS.GIO_MASTER_ENABLE` to clear (`e1000e_disable_pcie_master()`).
        MasterDisable => "STATUS.GIO_MASTER_ENABLE to clear",
        /// `EECD.AUTO_RD` after reset (`e1000e_get_auto_rd_done()`).
        AutoReadDone => "EECD.AUTO_RD (NVM auto-read after reset)",
        /// `EEMNGCTL` config-done bit (`e1000_get_cfg_done_82571()`).
        PhyCfgDone => "EEMNGCTL config done (PHY configuration)",
        /// `SWSM.SMBI` clear.
        SwsmSmbi => "SWSM.SMBI to clear (inter-port semaphore)",
        /// `SWSM.SWESMBI` latched.
        SwsmSwesmbi => "SWSM.SWESMBI to latch (firmware semaphore)",
        /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP` / `SWFLAG` latched.
        SwFlag => "EXTCNF_CTRL software flag",
        /// `STATUS.LAN_INIT_DONE` (`e1000_lan_init_done_ich8lan()`).
        LanInitDone => "STATUS.LAN_INIT_DONE",
        /// `FWSM.RSPCIPHY` (`e1000_check_reset_block_ich8lan()`).
        ResetBlock => "FWSM.RSPCIPHY (PHY reset block)",
        /// Flash cycle done (`e1000_flash_cycle_ich8lan()`).
        FlashCycle => "flash cycle done",
        /// Flash cycle not in progress (`e1000_flash_cycle_init_ich8lan()`).
        FlashIdle => "flash cycle not in progress",
        /// `STATUS.LU` on fiber/serdes (`e1000_poll_fiber_serdes_link_generic()`).
        FiberLinkUp => "STATUS.LU (fiber/serdes link)",
        /// `FWSM.ULP_CFG_DONE` to clear (`e1000_disable_ulp_lpt_lp()`).
        UlpCfgDone => "FWSM.ULP_CFG_DONE to clear",
        /// `CTRL_EXT.LPCD` after toggling LANPHYPC.
        LanPhyPcDone => "CTRL_EXT.LPCD (LANPHYPC toggle)",
        /// `STATUS.PCIM_STATE` to clear (DMoff exit, `e1000_watchdog_task()`).
        DmoffExit => "STATUS.PCIM_STATE to clear (DMoff exit)",
        /// `FEXT.PHY_CABLE_DISCONNECTED` (`e1000_enable_ulp_lpt_lp()`).
        CableDisconnected => "FEXT.PHY_CABLE_DISCONNECTED",
        /// `EECD.FLUPD` to clear.
        FlashUpdate => "EECD.FLUPD to clear",
        /// `BMSR.ANEGCOMPLETE` (`e1000_wait_autoneg()`; running out of time is
        /// not an error).
        Autoneg => "BMSR.ANEGCOMPLETE (autonegotiation)",
    }

    /// Arguments or configuration the driver rejected.
    pub enum Invalid {
        /// A descriptor ring must hold a multiple of 8 descriptors between
        /// 64 and 4096 (`E1000_MIN_TXD`, `E1000_MAX_TXD`,
        /// `REQ_TX_DESCRIPTOR_MULTIPLE`).
        RingSize(u32) => "ring of {} descriptors (64..=4096, multiple of 8)",
        /// A ring buffer is too small for its descriptor count.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A ring must be 16-byte aligned.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A queue index outside what this MAC has (0..2).
        QueueIndex(u8) => "no queue {}",
        /// A frame segment longer than a descriptor can describe.
        SegmentTooLong(u32) => "segment of {} bytes",
        /// A transmit with no bytes.
        EmptyFrame => "empty frame",
        /// A TSO payload longer than the 20-bit field.
        TsoPayload(u32) => "TSO payload of {} bytes",
        /// An Rx buffer size that `RCTL.BSIZE/BSEX` cannot encode.
        RxBufferSize(u32) => "Rx buffer size {} not encodable",
        /// A PHY register number above 31 without paging support.
        PhyRegister(u32) => "PHY register {:#x}",
        /// An NVM access out of bounds (`e1000e_read_nvm_eerd()`: "nvm
        /// parameter(s) out of bounds").
        NvmRange { offset: u16, words: u16, word_size: u16 } =>
            "{words} NVM words at {offset:#x} past the end ({word_size} words)",
        /// The flash register window was not supplied but this part needs it
        /// (`e1000_init_nvm_params_ich8lan()`: "Flash registers not mapped").
        FlashNotMapped => "flash registers not mapped",
        /// Flow control is still `FcMode::Default` where a resolved mode is
        /// needed (`-E1000_ERR_CONFIG`, "Flow control param set incorrectly").
        FlowControl => "flow control mode not resolved",
        /// LTR needs the maximum frame size (`e1000_platform_pm_pch_lpt()`).
        MaxFrameSizeUnset => "max_frame_size not set",
        /// Not enough free Tx descriptors.
        RingFull { need: u32, free: u32 } => "Tx ring full: need {need} descriptors, {free} free",
    }

    /// What this driver does not do (see the README's known gaps).
    pub enum Unsupported {
        /// The 80003ES2LAN (`80003es2lan.c`) is not ported.
        Es2lan => "80003ES2LAN",
        /// Forcing speed/duplex on this PHY.
        ForcedSpeedDuplex(PhyType) => "forced speed/duplex on a {:?} PHY",
        /// Cable length diagnostics on this PHY.
        CableLength(PhyType) => "cable length on a {:?} PHY",
        /// A PHY id lookup for a MAC the 82571 file does not cover.
        PhyIdFor(crate::quirks::MacType) => "82571 PHY id for {:?}",
    }

    /// Faults the device reported.
    pub enum Fault {
        /// The MDI controller reported an error on a PHY access
        /// (`E1000_MDIC_ERROR`, "MDI Read/Write PHY Reg Address %d Error").
        Mdi { reg: u8 } => "MDI access to PHY register {reg} failed",
        /// The MDI controller completed an access for a different register
        /// ("MDI Read offset error - requested %d, returned %d").
        MdicOffset { requested: u8, returned: u8 } =>
            "MDI offset error: requested {requested}, returned {returned}",
        /// The PHY identified itself as something this MAC should not have
        /// (`e1000_init_phy_params_82571()`: "PHY ID unknown").
        UnknownPhy { id: u32 } => "PHY ID unknown: {id:#010x}",
        /// The NVM checksum over words 0..=0x3F is not `0xBABA`.
        NvmChecksum { sum: u16 } => "NVM checksum invalid (sum {sum:#06x})",
        /// Neither ICH flash bank carries a valid signature.
        NoValidNvmBank => "no valid NVM bank present",
        /// An ICH flash cycle reported `FLCERR`.
        FlashCycle => "flash cycle error",
        /// The flash descriptor is invalid (`e1000_flash_cycle_init_ich8lan()`).
        FlashDescriptor => "flash descriptor invalid",
        /// A hardware semaphore could not be acquired.
        SemaphoreBusy(SemaphoreKind) => "cannot acquire the {} semaphore",
        /// Firmware blocks PHY reset (`E1000_BLK_PHY_RESET`).
        ResetBlocked => "PHY reset blocked by firmware",
        /// The tail register read back a different value than was written:
        /// ME firmware corrupted the doorbell (`e1000e_update_tdt_wa()`). Reset.
        DoorbellRejected => "ME firmware caused invalid tail write",
        /// The 82574 PHY hang detector fired twice in a row; reset.
        PhyHung => "PHY appears hung",
        /// Link is forced with autonegotiation off: there is no partner
        /// ability to resolve (`-E1000_ERR_CONFIG` from `check_for_link`).
        ForcedLink => "link forced with autonegotiation off",
        /// The Kumeran PCS lock was lost and gigabit has been disabled
        /// (`e1000_kmrn_lock_loss_workaround_ich8lan()`).
        PcsLock => "unable to acquire PCS lock; gigabit disabled",
        /// Link returned while entering ULP (`e1000_enable_ulp_lpt_lp()`).
        LinkDuringUlp => "link re-acquired during ULP entry",
        /// The LTR latency does not fit the scale field.
        LtrScale => "invalid LTR latency scale",
        /// A receive address register did not take the write (ME lock).
        RarWrite => "failed to write receive address",
        /// Every shared receive address register is locked by ME.
        ShraLocked => "all SHRA registers locked by ME",
        /// A PHY cable-length index outside the table.
        CableLengthIndex => "cable length index outside the table",
    }
}

/// Which e1000e-only semaphore protocol failed (the shared `SWSM` and
/// `EECD` grant protocols report a `Timeout` on their wait, as in igb/igc).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemaphoreKind {
    /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP` (82573/82574/82583).
    MdioOwnership,
    /// `EXTCNF_CTRL.SWFLAG` (ICH/PCH, `e1000_acquire_swflag_ich8lan()`).
    SwFlag,
}

impl fmt::Display for SemaphoreKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::MdioOwnership => "MDIO ownership",
            Self::SwFlag => "EXTCNF_CTRL.SWFLAG",
        })
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

/// A step whose failure Linux ignores and so does this driver, reported
/// through [`hw::ignore`] as an `Event::Ignored` instead of being dropped
/// silently (`docs/cohesion-pass-4.md` D8.6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// A PHY id read while probing addresses (`e1000e_determine_phy_address()`).
    PhyId,
    /// One write of the IGP3 init script (`e1000e_phy_init_script_igp3()`).
    Igp3InitScript,
    /// The Kumeran near-end loopback toggle (`e1000e_gig_downshift_workaround_ich8lan()`).
    KmrnLoopback,
    /// The IGP3 voltage regulator shutdown (`e1000e_igp3_phy_powerdown_workaround_ich8lan()`).
    Igp3PowerDown,
    /// Re-taking the PHY semaphore after the slow-MDIO probe (`e1000_phy_is_accessible_pchlan()`).
    PhySemaphore,
    /// Forcing or unforcing SMBus mode in the PHY (`CV_SMB_CTRL`).
    SmbusMode,
    /// The PHY writes that leave ULP (`e1000_disable_ulp_lpt_lp()`).
    UlpExit,
    /// A PHY reset whose failure the caller has no remedy for.
    PhyReset,
    /// Clearing a spare receive address (`e1000_init_hw_ich8lan()`).
    RarClear,
    /// Clearing the HV PHY statistics (`e1000_clear_hw_cntrs_ich8lan()`).
    HvStatsClear,
    /// Reading the PHY statistics page (`e1000e_update_phy_stats()`).
    HvStats,
    /// Copying the receive addresses to the PHY wakeup page (`e1000_copy_rx_addrs_to_phy_ich8lan()`).
    WakeupCopy,
    /// Disabling smart power down at reset (`e1000e_reset()`).
    SmartPowerDown,
    /// The flush descriptor of `e1000_flush_tx_ring()`.
    FlushTx,
    /// The 82577 jumbo IPG workaround (`e1000_setup_rctl()`).
    JumboIpg,
    /// Checking for a SmartSpeed downshift after link up.
    Downshift,
}

impl hw::Label for Step {
    const DEVICE: &'static str = crate::DEVICE;
    fn name(&self) -> &'static str {
        match self {
            Self::PhyId => "PhyId",
            Self::Igp3InitScript => "Igp3InitScript",
            Self::KmrnLoopback => "KmrnLoopback",
            Self::Igp3PowerDown => "Igp3PowerDown",
            Self::PhySemaphore => "PhySemaphore",
            Self::SmbusMode => "SmbusMode",
            Self::UlpExit => "UlpExit",
            Self::PhyReset => "PhyReset",
            Self::RarClear => "RarClear",
            Self::HvStatsClear => "HvStatsClear",
            Self::HvStats => "HvStats",
            Self::WakeupCopy => "WakeupCopy",
            Self::SmartPowerDown => "SmartPowerDown",
            Self::FlushTx => "FlushTx",
            Self::JumboIpg => "JumboIpg",
            Self::Downshift => "Downshift",
        }
    }
}

// The shared Intel protocols (`intel_eth`) report in this vocabulary: each
// of their labels has a same-named variant here.
impl From<intel_eth::Wait> for Wait {
    fn from(w: intel_eth::Wait) -> Self {
        match w {
            intel_eth::Wait::MdicReady => Self::MdicReady,
            intel_eth::Wait::EerdDone => Self::EerdDone,
            intel_eth::Wait::EewrDone => Self::EewrDone,
            intel_eth::Wait::SwsmSmbi => Self::SwsmSmbi,
            intel_eth::Wait::SwsmSwesmbi => Self::SwsmSwesmbi,
            intel_eth::Wait::SwFwSync => Self::SwFwSync,
            intel_eth::Wait::NvmGrant => Self::NvmGrant,
        }
    }
}

impl From<intel_eth::Invalid> for Invalid {
    fn from(i: intel_eth::Invalid) -> Self {
        match i {
            intel_eth::Invalid::PhyRegister(r) => Self::PhyRegister(r),
            intel_eth::Invalid::NvmRange {
                offset,
                words,
                word_size,
            } => Self::NvmRange {
                offset,
                words,
                word_size,
            },
        }
    }
}

impl From<intel_eth::Fault> for Fault {
    fn from(f: intel_eth::Fault) -> Self {
        match f {
            intel_eth::Fault::Mdi { reg } => Self::Mdi { reg },
            intel_eth::Fault::MdicOffset {
                requested,
                returned,
            } => Self::MdicOffset {
                requested,
                returned,
            },
        }
    }
}
