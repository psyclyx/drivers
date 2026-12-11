//! Everything that can go wrong, as data.
//!
//! Linux reports failures as negative `IGC_ERR_*` codes and mostly logs and
//! carries on; the policy lives in `igc_reset()`, the watchdog and
//! `igc_reset_task()`. Here every failure is a value the caller sees.

use pure_hw::{PciId, RingError, Timeout, WaitError};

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
    /// The MDI controller reported an error on a PHY access (`MDIC.ERROR`,
    /// Linux "MDI Error", `-IGC_ERR_PHY`).
    MdicError {
        /// Register the access was for.
        reg: u8,
    },
    /// The shadow-RAM checksum over words `0..=0x3F` is not `0xBABA`
    /// (`igc_validate_nvm_checksum()`, "The NVM Checksum Is Not Valid").
    NvmChecksum {
        /// The sum that was computed.
        sum: u16,
    },
    /// An NVM access was out of bounds ("nvm parameter(s) out of bounds").
    NvmBounds {
        /// First word requested.
        offset: u16,
        /// Words requested.
        words: u16,
        /// Words the NVM has.
        word_size: u16,
    },
    /// An NVM write or checksum update on a part with no flash
    /// (`nvm.ops.write == NULL` when `EECD.FLASH_DETECTED` is clear).
    NoFlash,
    /// The MAC address is not a valid unicast address (`igc_probe()`:
    /// "Invalid MAC Address").
    InvalidMacAddress([u8; 6]),
    /// A hardware semaphore could not be acquired (`-IGC_ERR_NVM` from
    /// `igc_get_hw_semaphore_i225()`, `-IGC_ERR_SWFW_SYNC`).
    SemaphoreBusy(SemaphoreKind),
    /// A link or flow-control configuration that cannot be programmed
    /// (`-IGC_ERR_CONFIG`).
    Config(&'static str),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// A feature this crate does not implement (see the README).
    Unsupported(&'static str),
    /// A register reads all ones: the device is no longer on the bus
    /// (`igc_rd32()`: "PCIe link lost, device now detached").
    ControllerGone,
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `MDIC.READY` after an MDI transaction.
    MdicReady,
    /// `EERD.DONE` (shadow RAM read).
    EerdDone,
    /// `EEWR.DONE` (shadow RAM write, `igc_write_nvm_srwr()`).
    EewrDone,
    /// `EECD.FLUDONE` (`igc_pool_flash_update_done_i225()`).
    FlashUpdate,
    /// `STATUS.GIO_MASTER_ENABLE` to clear (`igc_disable_pcie_master()`).
    MasterDisable,
    /// `EECD.AUTO_RD` after reset (`igc_get_auto_rd_done()`).
    AutoReadDone,
    /// `SWSM.SMBI` clear.
    SwsmSmbi,
    /// `SWSM.SWESMBI` latched.
    SwsmSwesmbi,
    /// `SW_FW_SYNC` resource bits clear.
    SwFwSync,
    /// `PHPM.RST_COMP` after a PHY reset (`igc_phy_hw_reset()`).
    PhyResetComplete,
    /// PHY link after autoneg restart (`igc_setup_copper_link()`).
    CopperLinkUp,
    /// The Rx queues to stop in `igc_rx_fifo_flush_base()`.
    RxQueueDisable,
}

/// Which hardware semaphore failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SemaphoreKind {
    /// `SWSM.SMBI`/`SWESMBI` (`igc_get_hw_semaphore_i225()`).
    Swsm,
    /// `SW_FW_SYNC` resource bits (`igc_acquire_swfw_sync_i225()`).
    SwFwSync,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A ring must hold a multiple of 8 descriptors between 64 and 4096
    /// (`IGC_MIN_TXD`, `IGC_MAX_TXD`, `REQ_TX_DESCRIPTOR_MULTIPLE`).
    RingSize(u32),
    /// A ring buffer is too small for its descriptor count.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A ring must be 128-byte aligned.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A queue index outside 0..4.
    QueueIndex(u8),
    /// The PCI id is not in `igc_pci_tbl`.
    UnknownDevice(PciId),
    /// A transmit with no bytes.
    EmptyFrame,
    /// A frame shorter than the 17 bytes `TCTL.PSP` needs (Linux pads it;
    /// the payload is the caller's).
    ShortFrame(u32),
    /// A payload longer than the 18-bit `PAYLEN` field.
    PayloadTooLong(u32),
    /// An Rx buffer size `SRRCTL.BSIZEPKT` cannot encode (a multiple of
    /// 1 KiB up to 127 KiB).
    RxBufferSize(u32),
    /// A PHY register above 31 in MMD 0, or an MMD above 31.
    PhyRegister(u32),
    /// A RAR index beyond 16.
    RarIndex(usize),
    /// An MSI-X vector beyond `MAX_MSIX_ENTRIES`.
    Vector(u8),
    /// A forced speed/duplex that is not 10/100 half/full, or an empty
    /// advertisement.
    SpeedDuplex(u16),
    /// An RSS queue count outside 1..=4.
    RssQueues(u8),
    /// An MTU outside 68..=9216 (`ETH_MIN_MTU`, `MAX_STD_JUMBO_FRAME_SIZE`).
    Mtu(u32),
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
            Wait::EerdDone => "EERD.DONE (shadow RAM read)",
            Wait::EewrDone => "EEWR.DONE (shadow RAM write)",
            Wait::FlashUpdate => "EECD.FLUDONE (flash update)",
            Wait::MasterDisable => "STATUS.GIO_MASTER_ENABLE to clear",
            Wait::AutoReadDone => "EECD.AUTO_RD (NVM auto-read after reset)",
            Wait::SwsmSmbi => "SWSM.SMBI to clear (driver semaphore)",
            Wait::SwsmSwesmbi => "SWSM.SWESMBI to latch (firmware semaphore)",
            Wait::SwFwSync => "SW_FW_SYNC resource free",
            Wait::PhyResetComplete => "PHPM.RST_COMP (PHY reset completion)",
            Wait::CopperLinkUp => "PHY link after autoneg restart",
            Wait::RxQueueDisable => "RXDCTL.QUEUE_ENABLE to clear (Rx FIFO flush)",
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
            Error::NvmChecksum { sum } => {
                write!(f, "The NVM Checksum Is Not Valid (sum {sum:#06x})")
            }
            Error::NvmBounds {
                offset,
                words,
                word_size,
            } => write!(
                f,
                "nvm parameter(s) out of bounds: {words} words at {offset:#x}, size {word_size}"
            ),
            Error::NoFlash => f.write_str("no flash detected: the NVM is read-only"),
            Error::InvalidMacAddress(a) => write!(
                f,
                "Invalid MAC Address {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                a[0], a[1], a[2], a[3], a[4], a[5]
            ),
            Error::SemaphoreBusy(k) => write!(f, "cannot acquire {k:?} semaphore"),
            Error::Config(what) => write!(f, "configuration error: {what}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(what) => write!(f, "not implemented: {what}"),
            Error::ControllerGone => f.write_str("PCIe link lost (register reads all ones)"),
        }
    }
}

impl core::error::Error for Error {}
