//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux reports failures as negative errnos (`-EIO`, `-EBUSY`,
//! `-EOPNOTSUPP`) and mostly logs and carries on; the policy lives in
//! `ixgbe_reset()`, the service task and `ixgbe_probe()`. Here every
//! failure is a value the caller sees. The shared Intel protocols
//! (`intel_eth`'s `EERD` word transaction) report in this vocabulary too:
//! the rows marked "shared" take `intel_eth`'s values by `From`.

use hw::RingError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `EERD.DONE` after a word read (`ixgbe_poll_eerd_eewr_done()`, shared).
        EerdDone => "EERD.DONE (NVM read)",
        /// `EEWR.DONE` (shared).
        EewrDone => "EEWR.DONE (NVM write)",
        /// `EEC.GNT` (shared; unused: ixgbe reads through `EERD`).
        NvmGrant => "EEC.GNT (NVM grant)",
        /// `SWSM.SMBI` to read clear (`ixgbe_get_eeprom_semaphore()`, shared).
        SwsmSmbi => "SWSM.SMBI to clear (inter-driver semaphore)",
        /// `SWSM.SWESMBI` to latch (shared).
        SwsmSwesmbi => "SWSM.SWESMBI to latch (firmware semaphore)",
        /// The `GSSR`/`SW_FW_SYNC` resource bits to be free
        /// (`ixgbe_acquire_swfw_sync()`, shared).
        SwFwSync => "SW_FW_SYNC resource free",
        /// `SW_FW_SYNC.REGSMP` to read clear, X540+ (`ixgbe_get_swfw_sync_semaphore()`).
        SwFwRegsmp => "SW_FW_SYNC.REGSMP to clear (register semaphore)",
        /// `MSCA.MDI_COMMAND` to clear (`ixgbe_read_phy_reg_mdi()`; the
        /// shared `MDIC` label maps here).
        MdiCommand => "MSCA.MDI_COMMAND (clause 45 MDIO cycle)",
        /// `CTRL.GIO_DIS` to read set (`ixgbe_disable_pcie_primary()`).
        GioDisable => "CTRL.GIO_DIS to read back set",
        /// `STATUS.GIO` to clear: no primary requests pending.
        GioPending => "STATUS.GIO to clear (PCIe primary requests drained)",
        /// `CTRL.RST`/`LNK_RST` to self-clear (`ixgbe_reset_hw_*()`).
        ResetDone => "CTRL.RST to self-clear",
        /// `EEC.ARD` after reset.
        AutoReadDone => "EEC.ARD (NVM auto-read)",
        /// `RXDCTL.ENABLE` to read back (`ixgbe_rx_desc_queue_enable()`).
        RxQueueEnable => "RXDCTL.ENABLE to read back",
        /// `TXDCTL.ENABLE` to read back (`ixgbe_configure_tx_ring()`).
        TxQueueEnable => "TXDCTL.ENABLE to read back",
        /// `RXDCTL.ENABLE` to read back clear (`ixgbe_disable_rx_queue()`).
        RxQueueDisable => "RXDCTL.ENABLE to clear",
        /// `SECRXSTAT.SECRX_RDY` (`ixgbe_disable_rx_buff_generic()`).
        SecRxReady => "SECRXSTAT.SECRX_RDY (security Rx path idle)",
        /// `ANLP1.AN_STATE` to leave state 0 (`ixgbe_reset_pipeline_82599()`).
        AnState => "ANLP1 autonegotiation state to leave 0",
        /// `LINKS.KX_AN_COMP` (`ixgbe_setup_mac_link_82599()`).
        KxAnComplete => "LINKS.KX_AN_COMP (backplane autonegotiation)",
        /// `HICR.C` to clear: firmware finished a host interface command
        /// (`ixgbe_hic_unlocked()`).
        HostIf => "HICR.C to clear (firmware host interface command)",
        /// The SFP module's I2C acknowledge (`ixgbe_get_i2c_ack()`).
        I2cAck => "I2C ACK from the SFP module",
        /// The SFP module to release `SCL` (`ixgbe_raise_i2c_clk()`'s
        /// clock stretching).
        I2cClock => "I2C SCL to rise (clock stretching)",
        /// Link up after a link reset (`IXGBE_LINK_UP_TIME`).
        LinkUp => "LINKS.UP",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A descriptor ring must hold a multiple of 8 descriptors between
        /// 64 and the MAC's maximum (`IXGBE_MIN_TXD`, `IXGBE_MAX_TXD_*`,
        /// `IXGBE_REQ_TX_DESCRIPTOR_MULTIPLE`).
        RingSize(u32) => "ring of {} descriptors (64.., multiple of 8)",
        /// A ring buffer is too small for its descriptor count.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A ring must be 128-byte aligned (`TDBAL`/`RDBAL` bits 6:0 are
        /// ignored).
        BufferMisaligned { align: u64 } => "ring buffer not {align}-byte aligned",
        /// A queue index outside what this MAC has.
        QueueIndex(u16) => "no queue {}",
        /// An MSI-X vector outside what this MAC has.
        VectorIndex(u16) => "no MSI-X vector {}",
        /// A transmit with no bytes.
        EmptyFrame => "empty frame",
        /// A payload longer than the 18-bit `PAYLEN` field.
        PayloadTooLong(u32) => "payload of {} bytes exceeds PAYLEN",
        /// An Rx buffer size `SRRCTL.BSIZEPKT` cannot encode (1 KiB
        /// multiples to 127 KiB).
        RxBufferSize(u32) => "Rx buffer of {} bytes (1 KiB multiples to 127 KiB)",
        /// A PHY register number the shared `MDIC` protocol rejects (shared).
        PhyRegister(u32) => "PHY register {:#x}",
        /// An NVM access outside the NVM (shared).
        NvmRange { offset: u16, words: u16, word_size: u16 } =>
            "NVM words {offset:#x}+{words} outside a {word_size}-word NVM",
        /// A RAR index beyond `num_rar_entries` (`ixgbe_set_rar_generic()`: `-EINVAL`).
        RarIndex(usize) => "no receive address register {}",
        /// A host interface buffer of a length firmware rejects
        /// (`ixgbe_hic_unlocked()`: not a dword multiple, or over 1792).
        HostIfLength(usize) => "host interface buffer of {} bytes",
        /// No speed both requested and supported (`ixgbe_setup_mac_link_82599()`: `-EINVAL`).
        LinkSpeed(u32) => "no supported speed in {:#x}",
        /// A redirection table with an entry naming a queue the MAC
        /// cannot address in `RETA` (4 bits on 82599/X540, 6 on X550).
        RetaEntry(u8) => "redirection table entry {} out of range",
    }

    /// What this driver does not do (README, known gaps).
    pub enum Unsupported {
        /// The 82598: a different MAC generation Linux keeps in
        /// `ixgbe_82598.c`.
        Mac82598 => "82598 MAC",
        /// X550EM link setup: the iXFI/KR/SGMII programming over the IOSF
        /// sideband and the firmware-managed PHYs (`ixgbe_x550.c`).
        X550emLink => "X550EM link setup (IOSF sideband, firmware PHY)",
        /// QSFP+ modules (`ixgbe_identify_qsfp_module_generic()`).
        Qsfp => "QSFP+ module",
        /// A copper PHY other than the X540/X550 internal one (TN1010,
        /// X557, the 82599 T3 LOM).
        ExternalPhy { id: u32 } => "external PHY {id:#010x}",
        /// An SFP module Linux refuses (`ixgbe_identify_sfp_module_generic()`:
        /// "SFP+ module not supported").
        SfpModule { identifier: u8, comp_10g: u8, comp_1g: u8 } =>
            "SFP module (identifier {identifier:#x}, 10G codes {comp_10g:#x}, 1G codes {comp_1g:#x})",
    }

    /// Faults the device reports.
    pub enum Fault {
        /// The shared `MDIC` error (shared; ixgbe's MDIO has no error bit).
        Mdi { reg: u8 } => "MDI error on PHY register {reg:#x}",
        /// The NVM checksum over the checksummed words and sections does
        /// not match the stored word (`ixgbe_validate_eeprom_checksum_*()`).
        NvmChecksum { calculated: u16, stored: u16 } =>
            "NVM checksum invalid (calculated {calculated:#06x}, stored {stored:#06x})",
        /// The station address in `RAR[0]` is multicast or zero
        /// (`ixgbe_probe()`: "invalid MAC address", `-EIO`).
        InvalidMacAddr { addr: [u8; 6] } => "invalid MAC address {addr:02x?}",
        /// No clause-45 PHY answered at any address (`ixgbe_identify_phy_generic()`).
        NoPhy => "no PHY found",
        /// The SFP module did not acknowledge an I2C byte after every retry
        /// (`ixgbe_read_i2c_byte_generic_int()`).
        I2c { offset: u8 } => "SFP I2C read of byte {offset:#x} failed",
        /// No SFP module in the cage (`ixgbe_sfp_type_not_present`, `-ENOENT`).
        SfpNotPresent => "no SFP module present",
        /// The NVM has no PHY init sequence for this module
        /// (`ixgbe_get_sfp_init_sequence_offsets()`).
        SfpInitSequence { sfp_type: u16 } => "no SFP init sequence for module type {sfp_type}",
        /// Firmware has not enabled the host interface (`HICR.EN` clear).
        HostIfDisabled => "firmware host interface disabled",
        /// Firmware finished a command without `HICR.SV`.
        HostIfStatus { hicr: u32 } => "firmware host interface command failed (HICR {hicr:#x})",
        /// `AUTOC` names no link mode Linux knows
        /// (`ixgbe_get_link_capabilities_82599()`: `-EIO`).
        LinkMode { autoc: u32 } => "AUTOC link mode unknown ({autoc:#x})",
    }
}

impl From<intel_eth::Wait> for Wait {
    fn from(w: intel_eth::Wait) -> Self {
        match w {
            intel_eth::Wait::MdicReady => Self::MdiCommand,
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

#[cfg(test)]
mod tests {
    use super::*;
    use hw::error::Kind;
    use std::string::ToString;

    #[test]
    fn shared_rows_convert_and_classify() {
        let e: Error = Error::Device(intel_eth::Fault::Mdi { reg: 3 }.into());
        assert_eq!(e.kind(), Kind::Device);
        assert_eq!(Wait::from(intel_eth::Wait::EerdDone), Wait::EerdDone);
        let e: Error = Fault::NvmChecksum {
            calculated: 1,
            stored: 2,
        }
        .into();
        assert!(e.to_string().contains("0x0001"));
        let e: Error = Unsupported::X550emLink.into();
        assert_eq!(e.kind(), Kind::Unsupported);
    }
}
