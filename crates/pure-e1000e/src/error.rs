//! Everything that can go wrong, as data.
//!
//! Linux reports failures as negative `E1000_ERR_*` codes and mostly logs
//! and carries on; the policy lives in `e1000e_reset()`, the watchdog and
//! `e1000_reset_task()`. Here every failure is a value the caller sees, so
//! it can decide between retrying, resetting and giving up.

use pure_hw::{RingError, Timeout, WaitError};

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The MDI controller reported an error on a PHY access
    /// (`E1000_MDIC_ERROR`, Linux "MDI Read/Write PHY Reg Address %d Error").
    MdicError {
        /// Register the access was for.
        reg: u8,
    },
    /// The MDI controller completed an access for a different register than
    /// requested (Linux "MDI Read offset error - requested %d, returned %d").
    MdicOffsetMismatch {
        /// Requested register.
        requested: u8,
        /// Register the controller reported.
        returned: u8,
    },
    /// The PHY identified itself as something this MAC should not have
    /// (`e1000_init_phy_params_82571()`: "PHY ID unknown").
    UnknownPhy {
        /// `MII_PHYSID1 << 16 | MII_PHYSID2`.
        id: u32,
    },
    /// The NVM checksum over words 0..=0x3F is not `0xBABA`
    /// (`e1000e_validate_nvm_checksum_generic()`).
    NvmChecksum {
        /// The sum that was computed.
        sum: u16,
    },
    /// An NVM access was out of bounds (`e1000e_read_nvm_eerd()`: "nvm
    /// parameter(s) out of bounds").
    NvmBounds {
        /// First word requested.
        offset: u16,
        /// Words requested.
        words: u16,
        /// Words the NVM has.
        word_size: u16,
    },
    /// Neither ICH flash bank carries a valid signature
    /// (`e1000_valid_nvm_bank_detect_ich8lan()`: "No valid NVM bank present").
    NoValidNvmBank,
    /// An ICH flash cycle reported `FLCERR` every retry.
    FlashCycleError,
    /// The flash descriptor is invalid (`e1000_flash_cycle_init_ich8lan()`).
    FlashDescriptorInvalid,
    /// The hardware semaphore could not be acquired (`-E1000_ERR_NVM` /
    /// `-E1000_ERR_PHY` from the `acquire` ops).
    SemaphoreBusy(SemaphoreKind),
    /// Firmware blocks PHY reset (`E1000_BLK_PHY_RESET`); the link is left
    /// as firmware configured it.
    ResetBlocked,
    /// A flow-control or link configuration that cannot be programmed
    /// (`-E1000_ERR_CONFIG`).
    Config(&'static str),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// This MAC family or feature is not implemented here (an honest gap,
    /// see the README).
    Unsupported(&'static str),
    /// The tail register read back a different value than was written: ME
    /// firmware corrupted the doorbell (`e1000e_update_tdt_wa()` /
    /// `e1000e_update_rdt_wa()`, `FLAG2_PCIM2PCI_ARBITER_WA`). The caller
    /// should reset.
    DoorbellRejected,
    /// A register reads all ones: the device is no longer on the bus
    /// (`STATUS` at the start of every control-path operation, or the
    /// register a wait was polling).
    ControllerGone,
    /// The 82574 PHY hang detector fired twice in a row
    /// (`e1000e_check_82574_phy_workaround()`); reset.
    PhyHung,
    /// The flash register window was not supplied but this part needs it
    /// (`e1000_init_nvm_params_ich8lan()`: "Flash registers not mapped").
    FlashNotMapped,
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `MDIC.READY` after an MDI transaction.
    MdicReady,
    /// `EERD.DONE` / `EEWR.DONE`.
    EerdDone,
    /// `EECD.GNT` after `EECD.REQ` (`e1000e_acquire_nvm()`).
    NvmGrant,
    /// `STATUS.GIO_MASTER_ENABLE` to clear (`e1000e_disable_pcie_master()`).
    MasterDisable,
    /// `EECD.AUTO_RD` after reset (`e1000e_get_auto_rd_done()`).
    AutoReadDone,
    /// `EEMNGCTL` config-done bit (`e1000_get_cfg_done_82571()`).
    PhyCfgDone,
    /// `SWSM.SMBI` clear.
    SwsmSmbi,
    /// `SWSM.SWESMBI` latched.
    SwsmSwesmbi,
    /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP` / `SWFLAG` latched.
    SwFlag,
    /// `STATUS.LAN_INIT_DONE` (`e1000_lan_init_done_ich8lan()`).
    LanInitDone,
    /// `FWSM.RSPCIPHY` (`e1000_check_reset_block_ich8lan()`).
    ResetBlock,
    /// Flash cycle done (`e1000_flash_cycle_ich8lan()`).
    FlashCycle,
    /// Flash cycle not in progress (`e1000_flash_cycle_init_ich8lan()`).
    FlashIdle,
    /// `STATUS.LU` on fiber/serdes (`e1000_poll_fiber_serdes_link_generic()`).
    FiberLinkUp,
    /// `FWSM.ULP_CFG_DONE` to clear (`e1000_disable_ulp_lpt_lp()`).
    UlpCfgDone,
    /// `CTRL_EXT.LPCD` after toggling LANPHYPC.
    LanPhyPcDone,
    /// `STATUS.PCIM_STATE` to clear (DMoff exit, `e1000_watchdog_task()`).
    DmoffExit,
    /// `FEXT.PHY_CABLE_DISCONNECTED` (`e1000_enable_ulp_lpt_lp()`).
    CableDisconnected,
    /// `EECD.FLUPD` to clear.
    FlashUpdate,
}

/// Which hardware semaphore protocol failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemaphoreKind {
    /// `SWSM.SMBI`/`SWESMBI` (82571/82572, `e1000_get_hw_semaphore_82571()`).
    Swsm,
    /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP` (82573/82574/82583,
    /// `e1000_get_hw_semaphore_82573()`).
    MdioOwnership,
    /// `EXTCNF_CTRL.SWFLAG` (ICH/PCH, `e1000_acquire_swflag_ich8lan()`).
    SwFlag,
    /// `EECD.REQ`/`GNT` (`e1000e_acquire_nvm()`).
    NvmGrant,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A descriptor ring must hold a multiple of 8 descriptors between 64
    /// and 4096 (`E1000_MIN_TXD`, `E1000_MAX_TXD`, `REQ_TX_DESCRIPTOR_MULTIPLE`).
    RingSize(u32),
    /// A ring buffer is too small for its descriptor count.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A ring must be 16-byte aligned (descriptor base registers are
    /// 128-byte aligned on the 82574L; Linux allocates whole pages).
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A queue index outside what this MAC has (0..2).
    QueueIndex(u8),
    /// The PCI id is not in `e1000_pci_tbl`.
    UnknownDevice(pure_hw::PciId),
    /// A frame segment longer than a descriptor can describe.
    SegmentTooLong(u32),
    /// A transmit with no bytes.
    EmptyFrame,
    /// A TSO payload longer than the 20-bit field.
    TsoPayload(u32),
    /// An Rx buffer size that `RCTL.BSIZE/BSEX` cannot encode.
    RxBufferSize(u32),
    /// A PHY register number above 31 without paging support.
    PhyRegister(u32),
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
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

impl Error {
    /// A [`WaitError`] from polling for `what`.
    #[must_use]
    pub fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Timeout(timeout) => Error::Timeout {
                waiting_for: what,
                timeout,
            },
            WaitError::Gone => Error::ControllerGone,
        }
    }
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Wait::MdicReady => "MDIC.READY (MDI transaction)",
            Wait::EerdDone => "EERD/EEWR.DONE (NVM access)",
            Wait::NvmGrant => "EECD.GNT (NVM grant)",
            Wait::MasterDisable => "STATUS.GIO_MASTER_ENABLE to clear",
            Wait::AutoReadDone => "EECD.AUTO_RD (NVM auto-read after reset)",
            Wait::PhyCfgDone => "EEMNGCTL config done (PHY configuration)",
            Wait::SwsmSmbi => "SWSM.SMBI to clear (inter-port semaphore)",
            Wait::SwsmSwesmbi => "SWSM.SWESMBI to latch (firmware semaphore)",
            Wait::SwFlag => "EXTCNF_CTRL software flag",
            Wait::LanInitDone => "STATUS.LAN_INIT_DONE",
            Wait::ResetBlock => "FWSM.RSPCIPHY (PHY reset block)",
            Wait::FlashCycle => "flash cycle done",
            Wait::FlashIdle => "flash cycle not in progress",
            Wait::FiberLinkUp => "STATUS.LU (fiber/serdes link)",
            Wait::UlpCfgDone => "FWSM.ULP_CFG_DONE to clear",
            Wait::LanPhyPcDone => "CTRL_EXT.LPCD (LANPHYPC toggle)",
            Wait::DmoffExit => "STATUS.PCIM_STATE to clear (DMoff exit)",
            Wait::CableDisconnected => "FEXT.PHY_CABLE_DISCONNECTED",
            Wait::FlashUpdate => "EECD.FLUPD to clear",
        })
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::MdicError { reg } => write!(f, "MDI access to PHY register {reg} failed"),
            Error::MdicOffsetMismatch {
                requested,
                returned,
            } => write!(
                f,
                "MDI offset error: requested {requested}, returned {returned}"
            ),
            Error::UnknownPhy { id } => write!(f, "PHY ID unknown: {id:#010x}"),
            Error::NvmChecksum { sum } => write!(f, "NVM checksum invalid (sum {sum:#06x})"),
            Error::NvmBounds {
                offset,
                words,
                word_size,
            } => write!(
                f,
                "NVM parameters out of bounds: {words} words at {offset:#x}, size {word_size}"
            ),
            Error::NoValidNvmBank => f.write_str("no valid NVM bank present"),
            Error::FlashCycleError => f.write_str("flash cycle error"),
            Error::FlashDescriptorInvalid => f.write_str("flash descriptor invalid"),
            Error::SemaphoreBusy(k) => write!(f, "cannot acquire {k:?} semaphore"),
            Error::ResetBlocked => f.write_str("PHY reset blocked by firmware"),
            Error::Config(what) => write!(f, "configuration error: {what}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(what) => write!(f, "not implemented: {what}"),
            Error::DoorbellRejected => f.write_str("ME firmware caused invalid tail write"),
            Error::ControllerGone => f.write_str("device not responding (STATUS reads all ones)"),
            Error::PhyHung => f.write_str("PHY appears hung"),
            Error::FlashNotMapped => f.write_str("flash registers not mapped"),
        }
    }
}

impl core::error::Error for Error {}
