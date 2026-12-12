//! Everything that can go wrong, as data.
//!
//! Linux turns most transport failures into a queued `reset_work`
//! (`mt792x_reset()`, `mt7915_reset()`); here they are errors the caller
//! sees, with the recovery Linux would run spelled out by
//! [`escalation`](crate::ctrl::escalation). A register reading all ones is
//! [`Error::Gone`].

use crate::wire::fw::FwError;
use crate::wire::mcu::Cmd;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `mt792xe_mcu_fw_pmctrl()`: `MT_CONN_ON_LPCTL.OWN_SYNC` set after
        /// `HOST_SET_OWN` (50 ms per try).
        FwOwn => "the firmware to take the power-control ownership",
        /// `__mt792xe_mcu_drv_pmctrl()`: `OWN_SYNC` clear after
        /// `HOST_CLR_OWN` (50 ms per try).
        DrvOwn => "the driver to take the power-control ownership",
        /// `mt7921e_driver_own()`: `MT_TOP_LPCR_HOST_BAND0.FW_OWN` clear
        /// (500 ms).
        DriverOwn => "MT_TOP_LPCR_HOST_FW_OWN to clear",
        /// `mt792x_wfsys_reset()`: `WFSYS_SW_INIT_DONE` (500 ms).
        WfsysInit => "the WiFi subsystem reset to finish",
        /// `mt792x_dma_disable()`: `GLO_CFG` TX/RX DMA busy clear (100 ms).
        DmaIdle => "the WFDMA engines to go idle",
        /// `mt792x_load_firmware()`: `MT_CONN_ON_MISC` firmware state
        /// `FW_PWR_ON` before download (1 s; Linux only warns).
        McuPowerOn => "the MCU to be ready for firmware download",
        /// `mt792x_load_firmware()`: `MT_TOP_MISC2_FW_N9_RDY` (1.5 s).
        N9Ready => "the N9 firmware to report ready",
        /// `mt7915_firmware_state()`: `MT_TOP_MISC.FW_STATE` (1 s).
        FwState => "the firmware state to change",
        /// `mt76_mcu_get_response()`: the response to an MCU command
        /// (`mcu.timeout`).
        Response(Cmd) => "the response to MCU command {}",
        /// Room on an MCU transmit ring (the device has not consumed what
        /// was queued).
        McuRing => "room on the MCU transmit ring",
        /// `mt7915_wfsys_reset()`: `MT_MCU_DUMMY_DEFAULT` back in
        /// `MT_MCU_WFDMA0_DUMMY_CR` (1 s; Linux logs and goes on).
        RomReset => "the ROM to restart after the subsystem reset",
        /// `mt7915_dma_enable()`: `MT_WFDMA_EXT_CSR_HIF_MISC_BUSY` clear (1 ms;
        /// Linux ignores it).
        HifIdle => "the host interface to go idle",
        /// `mt7915_wait_reset_state()`: the firmware's next system error
        /// recovery state in `MT_MCU_CMD` (30 s; Linux warns and goes on).
        SerStep => "the firmware's next system error recovery step",
        /// `mt7927_wfsys_reset()`: `MT7927_ROMCODE_INDEX` reads
        /// `MT7927_MCU_IDLE_VALUE` after the combo chip's subsystem reset
        /// (200 ms).
        RomIdle => "the MT7927 ROM to idle after the subsystem reset",
    }
    /// Arguments or states the driver rejected.
    pub enum Invalid {
        /// The operation needs another lifecycle state.
        State => "the device is not in a state for this",
        /// A ring geometry the hardware cannot take (a count outside
        /// `2..=4096`, or a buffer too small or misaligned).
        Ring => "invalid ring geometry or buffer",
        /// A frame with no segments, or more than a ring holds.
        Segments { count: usize } => "{count} segments cannot be queued",
        /// A segment longer than `MT_DMA_CTL_SD_LEN0` holds (16383 bytes).
        SegmentLength { len: u32 } => "segment of {len} bytes exceeds the 14-bit length field",
        /// A bus address beyond the 36 bits a descriptor carries.
        Address { addr: u64 } => "bus address {addr:#x} beyond 36 bits",
        /// Not enough free descriptors (`mt76_dma_tx_queue_skb_raw()`'s
        /// `queued + 1 >= ndesc - 1`, or a data frame's pairs).
        RingFull { need: u32, free: u32 } => "need {need} descriptors, {free} free",
        /// An MCU message larger than a staging slot.
        MessageTooLong { len: usize, max: usize } => "MCU message of {len} bytes exceeds the {max}-byte slot",
        /// A caller buffer too small for what was asked of it.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A firmware file that does not parse.
        Firmware(FwError) => "firmware: {}",
        /// The chip has no such queue (an MCU WA ring on an MT7902).
        NoQueue => "the chip has no such queue",
    }
    /// What this driver does not do.
    pub enum Unsupported {
        /// An operation of another chip family (`ser` on an MT7921).
        Family { op: &'static str } => "{op} on a chip of another family",
    }
    /// What the device or its firmware reported.
    pub enum Fault {
        /// The firmware answered an MCU command with a non-zero status.
        Mcu { cmd: Cmd, status: u32 } => "MCU command {cmd} failed with status {status:#x}",
        /// `PATCH_SEM_CONTROL` get answered neither "already downloaded"
        /// nor "semaphore taken" ("Failed to get patch semaphore").
        PatchSemaphore(u8) => "patch semaphore not granted (status {})",
        /// `PATCH_SEM_CONTROL` release failed ("Failed to release patch
        /// semaphore").
        PatchRelease(u8) => "patch semaphore not released (status {})",
        /// The ownership handshake failed every retry ("driver own failed",
        /// "firmware own failed").
        Ownership => "the power-control ownership handshake failed",
        /// The firmware sent a core dump (`MCU_EVENT_COREDUMP`): it
        /// asserted.
        FirmwareAssert => "the firmware asserted (core dump)",
        /// `MT_MCU_CMD` reported a WM or WA watchdog
        /// (`MT_MCU_CMD_WDT_MASK`): the firmware crashed.
        Watchdog { mcu_cmd: u32 } => "firmware watchdog (MT_MCU_CMD {mcu_cmd:#010x})",
        /// `MT_MCU_CMD` asked for a system error recovery step
        /// (`MT_MCU_CMD_ERROR_MASK`).
        Ser { mcu_cmd: u32 } => "system error recovery requested (MT_MCU_CMD {mcu_cmd:#010x})",
        /// The firmware state did not reach what a step needs.
        FwState { state: u8 } => "firmware state {state}",
        /// An MCU event too short for its header, or longer than a buffer.
        BadEvent { len: usize } => "malformed MCU event of {len} bytes",
        /// The WFDMA lost its configuration (`MT_WFDMA_NEED_REINIT`
        /// cleared): the rings must be reprogrammed.
        NeedReinit => "the WFDMA lost its ring configuration",
    }
}

impl From<FwError> for Error {
    fn from(e: FwError) -> Self {
        Invalid::Firmware(e).into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn display_and_kind() {
        let e = Error::from(Fault::Mcu {
            cmd: Cmd::PATCH_FINISH_REQ,
            status: 1,
        });
        assert!(e.to_string().contains("PATCH_FINISH_REQ"), "{e}");
        assert_eq!(e.kind(), hw::Kind::Device);
        assert_eq!(
            Error::from(Invalid::RingFull { need: 2, free: 1 }).to_string(),
            "invalid argument: need 2 descriptors, 1 free"
        );
        assert_eq!(Error::from(FwError::Truncated).kind(), hw::Kind::Invalid);
    }
}
