//! Everything that can go wrong, as data. Linux turns most of these into
//! `-EIO` plus a state transition; here they are [`Fault`]s the caller
//! sees, with the next step spelled out by
//! [`escalation`](crate::host::escalation).

use crate::wire::Ee;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `mhi_poll_reg_field(MHICTRL, MHICTRL_RESET_MASK, 0)`.
        Reset => "MHICTRL.RESET to clear",
        /// `mhi_poll_reg_field(MHISTATUS, MHISTATUS_READY_MASK, 1)`.
        Ready => "MHISTATUS.READY",
        /// `mhi_fw_load_bhi()`: `BHI_STATUS` to leave reset.
        BhiTransfer => "the BHI image transfer",
        /// `mhi_fw_load_bhie()`: `BHIE_TXVECSTATUS` to report.
        BhieTransfer => "the BHIe image transfer",
        /// `mhi_sync_power_up()`: the device to reach mission mode.
        MissionMode => "the device to enter mission mode",
        /// `mhi_update_channel_state()`: a command completion.
        CmdCompletion => "a command completion",
        /// `__mhi_device_get_sync()`: the host PM state to reach M0.
        M0 => "M0",
        /// `mhi_download_rddm_image()`: `BHIE_RXVECSTATUS` to report.
        Rddm => "the RDDM image download",
        /// `mhi_force_rddm_mode()`: the EE to become RDDM.
        RddmEntry => "the device to enter RDDM",
        /// A reset command whose failure Linux only logs
        /// (`mhi_unprepare_channel()`).
        ChannelReset => "the channel reset",
    }
    /// Arguments, buffers or states the core rejected.
    pub enum Invalid {
        /// A channel number at or past `max_channels` (`parse_ch_cfg()`).
        ChannelNumber { chan: u32, max: u32 } => "channel {chan} is not below max_channels {max}",
        /// A ring with fewer than two elements.
        NoElements { ring: u32 } => "ring {ring} has fewer than two elements",
        /// A channel naming an event ring that does not exist.
        EventRing { chan: u32, ring: u32 } => "channel {chan} names missing event ring {ring}",
        /// The host's const `E` differs from the configured event rings.
        EventCount { have: usize, need: usize } => "{have} event ring buffers for {need} event rings",
        /// A buffer smaller than its ring or table.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer not aligned as the ring needs (`mhi_alloc_aligned_ring()`).
        Misaligned { align: u64 } => "buffer not aligned to {align:#x}",
        /// The operation needs [`Host::prepare`](crate::Host::prepare) first.
        NotPrepared => "the host is not prepared for power up",
        /// The host is not in a state for this operation.
        HostState => "the host is not in a state for this",
        /// The load type needs an image the caller did not give.
        NoImage => "no image for this firmware load",
        /// A register offset the device reported is out of range
        /// (`BHIOFF`, `BHIEOFF`, `CHDBOFF`, `ERDBOFF`).
        Offset { which: u32, off: u32 } => "register block {which} offset {off:#x} out of range",
        /// The channel may not be used in the current EE.
        ChannelEe { chan: u32, ee: Ee } => "channel {chan} not usable in EE {ee}",
        /// The channel is not in a state for this.
        ChannelState { chan: u32 } => "channel {chan} is not in a state for this",
        /// The channel predates the last reset of the host.
        Stale { chan: u32 } => "channel {chan} predates the last MHI reset",
        /// The transfer ring is full (`-EAGAIN`).
        RingFull => "the transfer ring is full",
        /// The command ring is full (`-ENOMEM`).
        CmdRingFull => "the command ring is full",
        /// A buffer longer than a transfer element can describe.
        TooLong { len: u32 } => "buffer of {len} bytes exceeds the 64 KiB element limit",
        /// The channel is not in the controller's table.
        NoSuchChannel { chan: u32 } => "channel {chan} is not configured",
        /// The controller enabled no RDDM.
        NoRddm => "the controller has no RDDM image",
    }
    /// What the core does not do.
    pub enum Unsupported {
        /// Offload channels and event rings (managed by a client).
        Offload => "offload channels",
    }
    /// What the device reported.
    pub enum Fault {
        /// `BHI_STATUS_ERROR` ("Image transfer failed"); the error
        /// registers are [`Host::bhi_error`](crate::Host::bhi_error).
        BhiError { code: u32 } => "BHI image transfer failed (error code {code:#x})",
        /// `BHIE_TXVECSTATUS` other than XFER_COMPL.
        BhieError { status: u32 } => "BHIe image transfer failed (status {status})",
        /// The device is not in an EE it can power up from
        /// ("is not a valid EE for power on").
        BadEe(Ee) => "{} is not a valid EE for power on",
        /// The mission-mode event came but `BHI_EXECENV` disagrees.
        NotMissionMode(Ee) => "EE {} is not mission mode",
        /// The device reported `SYS_ERR` (`MHISTATUS`, a state change event).
        SysErr => "the device reported a system error",
        /// The device entered RDDM (a crash dump is waiting).
        Rddm => "the device entered RAM dump mode",
        /// A command completed with a code other than SUCCESS.
        CmdFailed { chan: u32, code: u8 } => "command for channel {chan} failed with code {code:#x}",
        /// An event points outside its ring (`is_valid_ring_ptr()`).
        BadRingPtr { ptr: u64 } => "event pointer {ptr:#x} outside its ring",
        /// A transfer event names a TRE that is not the next one.
        UnexpectedTre { ptr: u64 } => "transfer event for unexpected TRE {ptr:#x}",
        /// The host PM state refused a transition (`mhi_tryset_pm_state()`).
        PmTransition { from: u32, to: u32 } => "PM state {from:#x} cannot move to {to:#x}",
        /// The host PM state is an error state (`MHI_PM_IN_ERROR_STATE`).
        PmError { pm: u32 } => "PM state {pm:#x} is an error state",
        /// `BHIE_RXVECSTATUS` other than XFER_COMPL.
        RddmFailed { status: u32 } => "RDDM transfer failed (status {status})",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn display() {
        let s = Error::from(Fault::BadEe(Ee::SBL)).to_string();
        assert!(
            s.ends_with("SECONDARY BOOTLOADER is not a valid EE for power on"),
            "{s}"
        );
        assert_eq!(Error::from(Fault::SysErr).kind(), hw::Kind::Device);
    }
}
