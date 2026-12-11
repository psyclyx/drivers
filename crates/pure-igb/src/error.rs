//! Everything that can go wrong, as data.
//!
//! Linux reports failures as negative `E1000_ERR_*` codes and mostly logs
//! and carries on; the policy lives in `igb_reset()`, the watchdog and
//! `igb_reset_task()`. Here every failure is a value the caller sees, so it
//! can decide between retrying, resetting and giving up.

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
    /// (`E1000_MDIC_ERROR`, Linux "MDI Error").
    MdicError {
        /// Register the access was for.
        reg: u8,
    },
    /// The PHY identified itself as something this MAC does not drive
    /// (`igb_init_phy_params_82575()`: `-E1000_ERR_PHY`).
    UnknownPhy {
        /// `PHY_ID1 << 16 | PHY_ID2`.
        id: u32,
    },
    /// The NVM checksum over words `offset..=offset+0x3F` is not `0xBABA`
    /// (`igb_validate_nvm_checksum()`).
    NvmChecksum {
        /// The sum that was computed.
        sum: u16,
        /// The region's first word (per-port regions on 82580/I350).
        offset: u16,
    },
    /// An NVM access was out of bounds (`igb_read_nvm_eerd()`: "nvm
    /// parameter(s) out of bounds").
    NvmBounds {
        /// First word requested.
        offset: u16,
        /// Words requested.
        words: u16,
        /// Words the NVM has.
        word_size: u16,
    },
    /// An iNVM word was not found in the OTP records
    /// (`igb_read_invm_word_i210()`: `-E1000_ERR_INVM_VALUE_NOT_FOUND`).
    InvmWordNotFound {
        /// The word address.
        address: u8,
    },
    /// The hardware semaphore could not be acquired (`-E1000_ERR_SWFW_SYNC`
    /// / `-E1000_ERR_NVM` from the `acquire` ops).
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
    /// A register reads all ones: the device is no longer on the bus
    /// (`STATUS` at the start of every control-path operation, or the
    /// register a wait was polling).
    ControllerGone,
    /// The I210 PLL workaround did not lock in `E1000_MAX_PLL_TRIES`
    /// (`igb_pll_workaround_i210()`).
    PllLock,
    /// `igb_init_hw()` reported an error (`igb_reset()`: "Hardware Error").
    HardwareError,
    /// A mailbox operation failed (`e1000_mbx.c`: `-E1000_ERR_MBX`).
    Mailbox(MbxError),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `MDIC.READY` after an MDI transaction.
    MdicReady,
    /// `EERD.DONE` / `EEWR.DONE`.
    EerdDone,
    /// `EECD.GNT` after `EECD.REQ` (`igb_acquire_nvm()`).
    NvmGrant,
    /// `STATUS.GIO_MASTER_ENABLE` to clear (`igb_disable_pcie_master()`).
    MasterDisable,
    /// `EECD.AUTO_RD` after reset (`igb_get_auto_rd_done()`).
    AutoReadDone,
    /// `EEMNGCTL` config-done bit (`igb_get_cfg_done_82575()`).
    PhyCfgDone,
    /// `SWSM.SMBI` clear.
    SwsmSmbi,
    /// `SWSM.SWESMBI` latched.
    SwsmSwesmbi,
    /// `SW_FW_SYNC` resource bits clear (`igb_acquire_swfw_sync_82575()`).
    SwFwSync,
    /// PHY link after autoneg restart (`igb_setup_copper_link()`).
    CopperLinkUp,
    /// PHY link after forcing speed/duplex.
    PhyForceLink,
    /// `PHY_STATUS.AUTONEG_COMPLETE` (`igb_wait_autoneg()`).
    AutonegComplete,
    /// `EECD.FLUDONE_I210` (`igb_pool_flash_update_done_i210()`).
    FlashUpdate,
    /// The PF mailbox lock (`igb_obtain_mbx_lock_pf()`).
    MailboxLock,
}

/// Which hardware semaphore protocol failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemaphoreKind {
    /// `SWSM.SMBI`/`SWESMBI` (`igb_get_hw_semaphore()`).
    Swsm,
    /// `SW_FW_SYNC` resource bits (`igb_acquire_swfw_sync_82575()`).
    SwFwSync,
    /// `EECD.REQ`/`GNT` (`igb_acquire_nvm()`).
    NvmGrant,
}

/// Mailbox failures (`e1000_mbx.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MbxError {
    /// `igb_obtain_mbx_lock_pf()`: the VF held the buffer every try.
    LockHeld,
    /// A message longer than the 16-word buffer.
    TooLong(usize),
    /// `igb_read_mbx_pf()`: nothing to read.
    NoMessage,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A descriptor ring must hold a multiple of 8 descriptors between 64
    /// and 4096 (`IGB_MIN_TXD`, `IGB_MAX_TXD`, `REQ_TX_DESCRIPTOR_MULTIPLE`).
    RingSize(u32),
    /// A ring buffer is too small for its descriptor count.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A ring must be 128-byte aligned (`TDBAL`/`RDBAL` ignore the low 7
    /// bits; Linux allocates whole pages).
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A queue index outside what this MAC has.
    QueueIndex(u8),
    /// The PCI id is not in `igb_pci_tbl`.
    UnknownDevice(pure_hw::PciId),
    /// A transmit with no bytes.
    EmptyFrame,
    /// A payload longer than the 18-bit `PAYLEN` field.
    PayloadTooLong(u32),
    /// An Rx buffer size `SRRCTL.BSIZEPKT` cannot encode (must be a
    /// multiple of 1 KiB up to 127 KiB).
    RxBufferSize(u32),
    /// A PHY register number above 31 without paging support.
    PhyRegister(u32),
    /// A RAR index beyond `rar_entry_count`.
    RarIndex(usize),
    /// An MSI-X vector beyond what the MAC has.
    Vector(u8),
    /// A VF index beyond 8.
    VfIndex(u8),
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<MbxError> for Error {
    fn from(e: MbxError) -> Self {
        Error::Mailbox(e)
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
            Wait::SwFwSync => "SW_FW_SYNC resource free",
            Wait::CopperLinkUp => "PHY link after autoneg restart",
            Wait::PhyForceLink => "PHY link after forcing speed/duplex",
            Wait::AutonegComplete => "PHY autoneg complete",
            Wait::FlashUpdate => "EECD.FLUDONE (I210 flash update)",
            Wait::MailboxLock => "PF mailbox lock",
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
            Error::UnknownPhy { id } => write!(f, "PHY ID unknown: {id:#010x}"),
            Error::NvmChecksum { sum, offset } => {
                write!(f, "NVM checksum invalid at {offset:#x} (sum {sum:#06x})")
            }
            Error::NvmBounds {
                offset,
                words,
                word_size,
            } => write!(
                f,
                "NVM parameters out of bounds: {words} words at {offset:#x}, size {word_size}"
            ),
            Error::InvmWordNotFound { address } => {
                write!(f, "iNVM word {address:#x} not found in OTP")
            }
            Error::SemaphoreBusy(k) => write!(f, "cannot acquire {k:?} semaphore"),
            Error::ResetBlocked => f.write_str("PHY reset blocked by firmware"),
            Error::Config(what) => write!(f, "configuration error: {what}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(what) => write!(f, "not implemented: {what}"),
            Error::ControllerGone => f.write_str("device not responding (STATUS reads all ones)"),
            Error::PllLock => f.write_str("I210 PLL did not lock"),
            Error::HardwareError => f.write_str("hardware error during init_hw"),
            Error::Mailbox(m) => write!(f, "mailbox: {m:?}"),
        }
    }
}

impl core::error::Error for Error {}
