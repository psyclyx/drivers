//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux `tg3.c` returns `-EBUSY`/`-ENODEV` from a timed-out wait, logs
//! ("tg3_stop_block timed out", "cannot enable BUFMGR"), and in places
//! carries on. Here every failure is a value: a bounded wait that runs out
//! is [`Error::Timeout`] naming the [`Wait`], a register reading all ones
//! (`pci_channel_offline()`, `pci_device_is_present()`) is
//! [`Error::Gone`], and where Linux deliberately ignores a failure the
//! driver reports it through `hw::ignore` and goes on, as Linux does.

use hw::RingError;

use crate::wire::fw::{FwError, Need};

hw::errors! {
    /// What a timed-out wait was for, by the Linux loop it bounds.
    pub enum Wait {
        /// `__tg3_readphy()`/`__tg3_writephy()`: `MAC_MI_COM` `MI_COM_BUSY` to clear.
        MiCom => "MI_COM_BUSY to clear (MDIO)",
        /// `tg3_bmcr_reset()`: `BMCR_RESET` to self-clear.
        BmcrReset => "BMCR_RESET to clear",
        /// `tg3_ape_lock()`: the grant register to equal the request.
        ApeLock => "the APE lock grant",
        /// `tg3_ape_event_lock()`: `APE_EVENT_STATUS_EVENT_PENDING` to clear.
        ApeEvent => "the APE to take the previous event",
        /// `tg3_wait_for_event_ack()`: `GRC_RX_CPU_DRIVER_EVENT` to clear.
        FwEventAck => "the bootcode to acknowledge a driver event",
        /// `tg3_poll_fw()`: the firmware mailbox to read `~MAGIC1`.
        Bootcode => "the bootcode to finish (NIC_SRAM_FIRMWARE_MBOX)",
        /// `tg3_nvram_lock()`: `SWARB_GNT1`.
        NvramLock => "the NVRAM arbitration grant",
        /// `tg3_nvram_exec_cmd()`: `NVRAM_CMD_DONE`.
        NvramCmd => "NVRAM_CMD_DONE",
        /// `tg3_nvram_read_using_eeprom()`: `EEPROM_ADDR_COMPLETE`.
        Eeprom => "EEPROM_ADDR_COMPLETE",
        /// `tg3_stop_block()`: a block's `*_MODE_ENABLE` to clear.
        StopBlock(u32) => "block at {:#x} to stop",
        /// `tg3_abort_hw()`: `TX_MODE_ENABLE` to clear.
        TxModeStop => "MAC_TX_MODE.ENABLE to clear",
        /// `tg3_reset_hw()`: `HOSTCC_MODE_ENABLE` to clear.
        HostccStop => "HOSTCC_MODE.ENABLE to clear",
        /// `tg3_reset_hw()`: `BUFMGR_MODE_ENABLE` to set.
        BufmgrEnable => "BUFMGR_MODE.ENABLE to set",
        /// `tg3_setup_copper_phy()`: `BMSR_LSTATUS` (its wait is not an error).
        LinkStatus => "BMSR link status",
        /// `tg3_setup_copper_phy()`: a non-zero `MII_TG3_AUX_STAT`.
        AuxStat => "the PHY to report speed (AUX_STAT)",
        /// `tg3_setup_copper_phy()`: a sane `BMCR`.
        BmcrSane => "a sane BMCR",
        /// `tg3_phy_copper_begin()`: the link to drop in loopback before forcing.
        ForcedLinkDown => "the link to drop before forcing speed",
        /// `tg3_abort_hw()` as a whole, whose failures `tg3_halt()` ignores.
        Abort => "the engines to stop (tg3_abort_hw)",
        /// A `tg3_ape_send_event()` whose failure Linux ignores.
        ApeStateChange => "the APE driver-state event",
        /// A PHY step whose failure Linux ignores (`tg3_phy_*` helpers).
        PhyStep => "a PHY register step",
        /// `tg3_setup_fiber_phy()`: the latched `MAC_STATUS` sync/config changes
        /// to clear (its wait is not an error).
        SerdesStatus => "MAC_STATUS sync and config changes to clear",
        /// `fiber_autoneg()`: the software 1000BASE-X autonegotiation (its
        /// end is not an error).
        FiberAneg => "1000BASE-X autonegotiation (software)",
        /// `tg3_poll_fw()` on a 5906: `VCPU_STATUS_INIT_DONE`.
        Vcpu => "the 5906 VCPU to finish its boot (VCPU_STATUS_INIT_DONE)",
        /// `tg3_wait_macro_done()`: the PHY DSP macro (`MII_TG3_DSP_CONTROL` bit 12).
        DspMacro => "the PHY DSP macro to finish",
        /// `tg3_setup_copper_phy()` on a BCM5401: the link after the DSP init.
        Bcm5401Link => "the BCM5401 link after its DSP init",
        /// `tg3_pause_cpu()`: `CPU_MODE_HALT` to read back (the CPU at this base).
        CpuHalt(u32) => "the CPU at {:#x} to halt",
        /// `tg3_pause_cpu_and_set_pc()`: `CPU_PC` to read back the start address.
        CpuPc(u32) => "the CPU at {:#x} to take its start address",
        /// A firmware load step whose failure Linux ignores (`tg3_nvram_lock()` around the halt).
        FirmwareStep => "a firmware load step",
        /// An external PHY step whose failure Linux ignores (`tg3_mdio_init()`'s reset, phylib's
        /// interrupt acknowledge).
        ExtPhyStep => "an external PHY step",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A ring buffer too small for its descriptor count.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} bytes, need {need}",
        /// A ring buffer not aligned as the chip needs.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A ring of the wrong size for this chip.
        RingSize { have: u32, need: u32 } => "ring of {have} descriptors, the chip uses {need}",
        /// More descriptors pending than the ring holds (`tg3_set_ringparam()`).
        Pending(u32) => "{} descriptors pending",
        /// An MTU outside `TG3_MIN_MTU..=TG3_MAX_MTU()`.
        Mtu(u32) => "MTU {} not supported by this chip",
        /// A transmit with no segments or an empty segment.
        EmptyFrame => "a transmit with no bytes",
        /// A segment longer than a BD's 16-bit length.
        SegmentTooLong(u32) => "segment of {} bytes",
        /// Not enough free BDs: reclaim and retry.
        RingFull { need: u32, free: u32 } => "transmit needs {need} BDs, {free} free",
        /// A segment the chip cannot DMA (`tg3_tx_frag_set()`'s hardware
        /// bugs: 8 bytes or less, a 4 GiB crossing); Linux copies the frame
        /// into one fresh buffer (`tigon3_dma_hwbug_workaround()`), and so
        /// must the caller.
        DmaHwBug => "segment hits a DMA hardware bug; linearize the frame",
        /// TSO asked of a chip without it (or without its TSO firmware), or IPv6
        /// TSO of firmware that segments IPv4 only.
        NoTso => "TSO not available on this chip",
        /// TSO headers longer than `TG3_FLAG_TSO_BUG` parts segment
        /// (`ETH_HLEN + hdr_len > 80`); Linux falls back to GSO.
        TsoHeaders(u32) => "TSO headers of {} bytes",
        /// An MSS that does not fit the BD (`> 0x3fff`).
        Mss(u32) => "MSS {}",
        /// An NVRAM offset out of range or unaligned.
        NvramOffset(u32) => "NVRAM offset {:#x}",
        /// The bootcode enabled the APE but no APE register window (BAR2) was handed in.
        NoApeWindow => "the APE is enabled but no APE window was given",
        /// A method needs [`Controller::probe`](crate::ctrl::Controller::probe) first.
        NotProbed => "probe the controller first",
        /// Coalescing parameters outside the chip's ranges (`tg3_set_coalesce()`).
        Coalesce => "coalescing parameters out of range",
        /// A receive queue without the jumbo ring at a jumbo MTU, or with
        /// it where the MTU (or the chip) uses none.
        JumboRing => "the jumbo ring does not match the MTU",
        /// A part before the 5705 DMAs its statistics: `up` needs a
        /// [`StatusBlock::with_stats`](crate::StatusBlock::with_stats).
        NoStatsBlock => "this chip needs a statistics block (StatusBlock::with_stats)",
        /// The caller's firmware image was refused (`tg3_request_firmware()`).
        Firmware(FwError) => "firmware image refused: {:?}",
        /// The chip cannot be opened without this image (the 5701 A0 fix).
        NoFirmware(Need) => "firmware image {:?} needed",
    }

    /// What this driver or chip does not do.
    pub enum Unsupported {
        /// A chip revision whose ASIC Linux does not know.
        Chip(u32) => "unknown chip revision {:#x}",
        /// The PCI id is not in `tg3_pci_tbl`.
        Device(hw::PciId) => "PCI device {} not in tg3_pci_tbl",
        /// A PCI-X or conventional-PCI part without a PCI-X capability
        /// (`tg3_get_invariants()`: "Cannot find PCI-X capability, aborting").
        NoPcix => "no PCI-X capability",
        /// No PHY id from the PHY, NIC SRAM or the subsystem table
        /// (`tg3_phy_probe()`: `-ENODEV`).
        NoPhy => "no PHY found",
        /// The board has no NVRAM and no address in NIC SRAM or the MAC.
        NoNvram => "no NVRAM",
    }

    /// Faults the device reported.
    pub enum Fault {
        /// `MI_COM_READ_FAILED`: the PHY did not answer.
        PhyReadFailed => "MDIO read failed",
        /// `tg3_ape_lock()` timed out and the request was revoked (`-EBUSY`).
        ApeBusy(u8) => "APE lock {} busy",
        /// `tg3_ape_send_event()`: the APE has no signature or is not ready (`-EAGAIN`).
        ApeNotReady => "APE firmware not ready",
        /// `tg3_process_error()`: flow attention, an MSI status error or a DMA status error.
        Chip { flow: u32, msi: u32, rdmac: u32, wdmac: u32 } => "chip error (flow {flow:#x}, msi {msi:#x}, rdma {rdmac:#x}, wdma {wdmac:#x})",
    }
}

impl From<RingError> for Invalid {
    #[inline]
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
    use std::string::ToString;

    #[test]
    fn messages() {
        let e: Error = Unsupported::Chip(0x5000).into();
        assert_eq!(e.to_string(), "unsupported: unknown chip revision 0x5000");
        assert_eq!(
            Wait::StopBlock(0x2c00).to_string(),
            "block at 0x2c00 to stop"
        );
        let e: Error = Invalid::RingFull { need: 3, free: 1 }.into();
        assert_eq!(e.kind(), hw::error::Kind::Invalid);
    }
}
