//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux reports failures as negative `E1000_ERR_*` codes and mostly logs
//! and carries on; the policy lives in `igb_reset()`, the watchdog and
//! `igb_reset_task()`. Here every failure is a value the caller sees, so it
//! can decide between retrying, resetting and giving up. The shared Intel
//! protocols (`intel_eth`) report in this vocabulary too: the rows marked
//! "shared" take `intel_eth`'s values by `From`.

use hw::RingError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `MDIC.READY` after an MDI transaction (shared).
        MdicReady => "MDIC.READY (MDI transaction)",
        /// `EERD.DONE` (shared).
        EerdDone => "EERD.DONE (NVM read)",
        /// `EEWR.DONE` (shared).
        EewrDone => "EEWR.DONE (NVM write)",
        /// `EECD.GNT` after `EECD.REQ` (`igb_acquire_nvm()`, shared).
        NvmGrant => "EECD.GNT (NVM grant)",
        /// `SWSM.SMBI` clear (shared).
        SwsmSmbi => "SWSM.SMBI to clear (inter-port semaphore)",
        /// `SWSM.SWESMBI` latched (shared).
        SwsmSwesmbi => "SWSM.SWESMBI to latch (firmware semaphore)",
        /// `SW_FW_SYNC` resource bits clear (`igb_acquire_swfw_sync_82575()`, shared).
        SwFwSync => "SW_FW_SYNC resource free",
        /// `STATUS.GIO_MASTER_ENABLE` to clear (`igb_disable_pcie_master()`).
        MasterDisable => "STATUS.GIO_MASTER_ENABLE to clear",
        /// `EECD.AUTO_RD` after reset (`igb_get_auto_rd_done()`).
        AutoReadDone => "EECD.AUTO_RD (NVM auto-read after reset)",
        /// `EEMNGCTL` config-done bit (`igb_get_cfg_done_82575()`).
        PhyCfgDone => "EEMNGCTL config done (PHY configuration)",
        /// PHY link after autoneg restart (`igb_setup_copper_link()`).
        CopperLinkUp => "PHY link after autoneg restart",
        /// PHY link after forcing speed/duplex.
        PhyForceLink => "PHY link after forcing speed/duplex",
        /// `PHY_STATUS.AUTONEG_COMPLETE` (`igb_wait_autoneg()`).
        AutonegComplete => "PHY autoneg complete",
        /// `EECD.FLUDONE_I210` (`igb_pool_flash_update_done_i210()`).
        FlashUpdate => "EECD.FLUDONE (I210 flash update)",
        /// The partner's receiver after a gigabit link-up
        /// (`PHY_1000T_STATUS.REMOTE_RX_STATUS`, `igb_watchdog_task()`).
        RemoteRx => "1000BASE-T remote receiver status",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A descriptor ring must hold a multiple of 8 descriptors between
        /// 64 and 4096 (`IGB_MIN_TXD`, `IGB_MAX_TXD`, `REQ_TX_DESCRIPTOR_MULTIPLE`).
        RingSize(u32) => "ring of {} descriptors (64..=4096, multiple of 8)",
        /// A ring buffer is too small for its descriptor count.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A ring must be 128-byte aligned (`TDBAL`/`RDBAL` ignore the low
        /// 7 bits; Linux allocates whole pages).
        BufferMisaligned { align: u64 } => "ring buffer not {align}-byte aligned",
        /// A queue index outside what this MAC has.
        QueueIndex(u8) => "no queue {}",
        /// A transmit with no bytes.
        EmptyFrame => "empty frame",
        /// A payload longer than the 18-bit `PAYLEN` field.
        PayloadTooLong(u32) => "payload of {} bytes exceeds PAYLEN",
        /// An Rx buffer size `SRRCTL.BSIZEPKT` cannot encode (a multiple of
        /// 1 KiB up to 127 KiB).
        RxBufferSize(u32) => "Rx buffer of {} bytes (1 KiB multiples to 127 KiB)",
        /// A PHY register number above 31 without paging support (shared).
        PhyRegister(u32) => "PHY register {:#x} above 31",
        /// A RAR index beyond `rar_entry_count`.
        RarIndex(usize) => "no receive address register {}",
        /// An NVM access outside the NVM (shared).
        NvmRange { offset: u16, words: u16, word_size: u16 } =>
            "NVM words {offset:#x}+{words} outside a {word_size}-word NVM",
    }

    /// What this driver does not do (README, known gaps).
    pub enum Unsupported {
        /// SerDes and SGMII ports: the PCS link setup and SFP probing.
        SerdesLink => "SerDes/SGMII link (PCS setup and SFP probing)",
        /// An SGMII PHY reached through `I2CCMD`.
        I2cPhy => "SGMII PHY behind I2CCMD",
    }

    /// Faults the device reports.
    pub enum Fault {
        /// `MDIC.E` on a PHY access (Linux "MDI Error", shared).
        Mdi { reg: u8 } => "MDI error on PHY register {reg:#x}",
        /// The PHY identified itself as something this MAC does not drive
        /// (`igb_init_phy_params_82575()`: `-E1000_ERR_PHY`).
        UnknownPhy { id: u32 } => "PHY ID unknown: {id:#010x}",
        /// The NVM checksum over words `offset..=offset+0x3F` is not
        /// `0xBABA` (`igb_validate_nvm_checksum()`).
        NvmChecksum { sum: u16, offset: u16 } => "NVM checksum invalid at {offset:#x} (sum {sum:#06x})",
        /// An iNVM word was not found in the OTP records
        /// (`igb_read_invm_word_i210()`).
        InvmWordNotFound { address: u8 } => "iNVM word {address:#x} not found in OTP",
        /// The station address in `RAR[0]` is multicast or zero
        /// (`igb_probe()`: "Invalid MAC Address", `-EIO`).
        InvalidMacAddr { addr: [u8; 6] } => "invalid MAC address {addr:02x?}",
    }
}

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

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}
