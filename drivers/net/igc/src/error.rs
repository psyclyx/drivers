//! Everything that can go wrong, as data.
//!
//! Linux reports failures as negative `IGC_ERR_*` codes and mostly logs and
//! carries on; the policy lives in `igc_reset()`, the watchdog and
//! `igc_reset_task()`. Here every failure is a value of the shared
//! [`hw::Error`] shape over this crate's vocabulary: a timed-out wait
//! names what it polled ([`Wait`]), a rejected argument says which
//! ([`Invalid`]), a device-reported failure says what the device did
//! ([`Fault`]), and a register reading all ones is `Error::Gone`
//! (`igc_rd32()`'s "PCIe link lost, device now detached").

use eth::MacAddr;
use hw::{PciId, RingError};

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `MDIC.READY` after an MDI transaction.
        MdicReady => "MDIC.READY (MDI transaction)",
        /// `EERD.DONE` (shadow RAM read).
        EerdDone => "EERD.DONE (shadow RAM read)",
        /// `EEWR.DONE` (shadow RAM write, `igc_write_nvm_srwr()`).
        EewrDone => "EEWR.DONE (shadow RAM write)",
        /// `EECD.FLUDONE` (`igc_pool_flash_update_done_i225()`).
        FlashUpdate => "EECD.FLUDONE (flash update)",
        /// `STATUS.GIO_MASTER_ENABLE` to clear (`igc_disable_pcie_master()`).
        MasterDisable => "STATUS.GIO_MASTER_ENABLE to clear",
        /// `EECD.AUTO_RD` after reset (`igc_get_auto_rd_done()`).
        AutoReadDone => "EECD.AUTO_RD (NVM auto-read after reset)",
        /// `SWSM.SMBI` clear.
        SwsmSmbi => "SWSM.SMBI to clear (driver semaphore)",
        /// `SWSM.SWESMBI` latched.
        SwsmSwesmbi => "SWSM.SWESMBI to latch (firmware semaphore)",
        /// `SW_FW_SYNC` resource bits clear.
        SwFwSync => "SW_FW_SYNC resource free",
        /// `EECD.GNT` (an `intel-eth` wait the I225 never runs: it has no
        /// `EECD.REQ`/`GNT` handshake).
        NvmGrant => "EECD.GNT (NVM grant)",
        /// `PHPM.RST_COMP` after a PHY reset (`igc_phy_hw_reset()`).
        PhyResetComplete => "PHPM.RST_COMP (PHY reset completion)",
        /// PHY link after autoneg restart (`igc_setup_copper_link()`).
        CopperLinkUp => "PHY link after autoneg restart",
        /// The Rx queues to stop in `igc_rx_fifo_flush_base()`.
        RxQueueDisable => "RXDCTL.QUEUE_ENABLE to clear (Rx FIFO flush)",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A ring must hold a multiple of 8 descriptors between 64 and 4096
        /// (`IGC_MIN_TXD`, `IGC_MAX_TXD`, `REQ_TX_DESCRIPTOR_MULTIPLE`).
        RingSize(u32) => "ring of {} descriptors (64..=4096, a multiple of 8)",
        /// A ring buffer is too small for its descriptor count.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A ring must be 128-byte aligned.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A queue index outside 0..4.
        QueueIndex(u8) => "no queue {}",
        /// The PCI id is not in `igc_pci_tbl`.
        UnknownDevice(PciId) => "{} is not in igc_pci_tbl",
        /// A transmit with no bytes.
        EmptyFrame => "empty frame",
        /// A frame shorter than the 17 bytes `TCTL.PSP` needs (Linux pads it;
        /// the payload is the caller's).
        ShortFrame(u32) => "frame of {} bytes is below the 17-byte minimum",
        /// A payload longer than the 18-bit `PAYLEN` field.
        PayloadTooLong(u32) => "payload of {} bytes exceeds PAYLEN",
        /// Fewer than `count + 5` descriptors free (`NETDEV_TX_BUSY`).
        TxRingFull { need: u32, free: u32 } => "tx ring full: need {need} descriptors, {free} free",
        /// An Rx buffer size `SRRCTL.BSIZEPKT` cannot encode (a multiple of
        /// 1 KiB up to 127 KiB).
        RxBufferSize(u32) => "Rx buffer of {} bytes (a multiple of 1 KiB up to 127 KiB)",
        /// A PHY register above 31 in MMD 0, or an MMD above 31.
        PhyRegister(u32) => "PHY register {:#x}",
        /// A RAR index beyond 16.
        RarIndex(usize) => "no receive address register {}",
        /// Every receive address filter is in use (`igc_add_mac_filter()`'s
        /// `-ENOSPC`).
        NoFreeFilter => "no free MAC address filter",
        /// An MSI-X vector beyond `MAX_MSIX_ENTRIES`.
        Vector(u8) => "no MSI-X vector {}",
        /// A forced speed/duplex that is not 10/100 half/full, or an empty
        /// advertisement.
        SpeedDuplex(u16) => "speed/duplex setting {:#x}",
        /// An RSS queue count outside 1..=4.
        RssQueues(u8) => "{} RSS queues (1..=4)",
        /// An MTU outside 68..=9216 (`ETH_MIN_MTU`, `MAX_STD_JUMBO_FRAME_SIZE`).
        Mtu(u32) => "MTU {} (68..=9216)",
        /// An NVM access out of bounds ("nvm parameter(s) out of bounds").
        NvmRange { offset: u16, words: u16, word_size: u16 } => "{words} NVM words at {offset:#x} (size {word_size})",
        /// A station address that is multicast or zero (`igc_set_mac()`'s
        /// `-EADDRNOTAVAIL`).
        MacAddress(MacAddr) => "{} is not a unicast address",
        /// Flow control left unresolved where a mode must be programmed
        /// (`igc_force_mac_fc()`: "Flow control param set incorrectly").
        FcUnresolved => "flow control mode not resolved",
        /// EEE asked for at half duplex (`igc_ethtool_set_eee()`).
        EeeHalfDuplex => "EEE unsupported at half duplex",
    }

    /// What this driver or device cannot do.
    pub enum Unsupported {
        /// An NVM write or checksum update on a part with no flash
        /// (`nvm.ops.write == NULL` when `EECD.FLASH_DETECTED` is clear).
        NoFlash => "no flash detected: the NVM is read-only",
    }

    /// Failures the device reports.
    pub enum Fault {
        /// The MDI controller reported an error on a PHY access (`MDIC.ERROR`,
        /// Linux "MDI Error", `-IGC_ERR_PHY`).
        Mdi { reg: u8 } => "MDI access to PHY register {reg} failed",
        /// The shadow-RAM checksum over words `0..=0x3F` is not `0xBABA`
        /// (`igc_validate_nvm_checksum()`).
        NvmChecksum { sum: u16 } => "The NVM Checksum Is Not Valid (sum {sum:#06x})",
        /// The NVM's station address is multicast or zero (`igc_probe()`:
        /// "Invalid MAC Address").
        MacAddress(MacAddr) => "Invalid MAC Address {}",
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

// The shared protocols (`intel-eth`'s MDIC, EERD/EEWR and semaphores)
// report in this vocabulary: each of their values has a same-named
// variant here.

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
            // Only e1000e asks the shared MDIC to check the echoed offset.
            intel_eth::Fault::MdicOffset { requested, .. } => Self::Mdi { reg: requested },
        }
    }
}
