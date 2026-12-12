//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed), `Gone` (the firmware status register read all
//! ones), `Invalid`, `Unsupported` and `Device` (a [`Fault`] the firmware
//! reported). Linux turns most of these into `-ENODEV` or
//! `megaraid_sas_kill_hba()`; the policy here is the caller's, helped by
//! [`crate::ctrl::next_escalation`].

use crate::ctrl::State;
use crate::regs::FwState;
use crate::wire::MfiStatus;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// The firmware to leave a state on its way to READY
        /// (`megasas_transition_to_ready()`: "FW state hasn't changed in
        /// 180 secs").
        FwState { state: FwState } => "firmware to leave state {state:?}",
        /// A polled frame's `cmd_status` to leave `0xFF`
        /// (`wait_and_poll()`).
        Polled { cmd: u8 } => "polled MFI command {cmd:#04x} to complete",
        /// `HostDiag.DIAG_WRITE_ENABLE` after the write sequence
        /// (`megasas_adp_reset_gen2()`).
        DiagWriteEnable => "host diagnostic write enable",
        /// `HostDiag.DIAG_RESET_ADAPTER` to clear after a diagnostic reset.
        DiagReset => "host diagnostic adapter reset to finish",
        /// Outstanding commands to complete before a reset
        /// (`megasas_wait_for_outstanding()`).
        Outstanding => "outstanding commands to complete",
        /// The pause after an online controller reset (Linux's
        /// `process_fw_state_change_wq()` sleeps it unconditionally).
        OcrSettle => "the firmware to settle after an adapter reset",
        /// The pause before `MFI_STOP_ADP` (`megaraid_sas_kill_hba()`).
        KillSettle => "commands in build to post before the adapter is stopped",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the frame format requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A control structure above 4 GiB: MFI controllers get 32-bit
        /// frame, reply queue and DCMD addresses (`megasas_set_dma_mask()`:
        /// a 32-bit coherent mask before Ventura).
        AboveFourGiB => "control memory above 4 GiB",
        /// More scatter/gather entries than the frame or the firmware takes
        /// (`build_ld_io: sge_count`, "DCDB too many SGE").
        TooManySegments { have: usize, max: usize } => "{have} segments, at most {max}",
        /// A queue of zero slots, or more than [`crate::io::MAX_SLOTS`] or
        /// the firmware's command count allows.
        Slots { slots: u32, max: u32 } => "{slots} command slots, at most {max}",
        /// A CDB longer than the 16 bytes of a pass-through frame.
        CdbLength(u8) => "CDB of {} bytes",
        /// The operation is not legal in this lifecycle state.
        State { state: State } => "controller is {state:?}",
        /// No free command slot.
        QueueFull => "no free command slot",
        /// A tag that is not outstanding.
        Tag(u8) => "tag {} is not outstanding",
        /// A [`crate::io::QueueState`] no queue of the given shape can be in:
        /// the consumer outside the reply queue, or a tag beyond the slots.
        QueueState => "queue state does not fit the queue",
    }

    /// Controller properties this driver does not support.
    pub enum Unsupported {
        /// A Fusion (Thunderbolt and later) controller: MPI2 request
        /// descriptors, not MFI frames (`megaraid_sas_fusion.c`).
        Fusion { device: u16 } => "Fusion controller {device:#06x} (MPI2 interface) not implemented",
        /// An adapter reset this chip does it through configuration space
        /// (`megasas_adp_reset_xscale()`), which this driver does not do.
        AdapterReset => "adapter reset not implemented for this chip",
        /// A DCMD the firmware does not implement (`MFI_STAT_INVALID_DCMD`/
        /// `INVALID_CMD`) where Linux has no fallback.
        Dcmd { opcode: u32 } => "DCMD {opcode:#010x} not supported by firmware",
    }

    /// What the firmware reported.
    pub enum Fault {
        /// The firmware is in `MFI_STATE_FAULT` (`megasas_transition_to_ready()`).
        Firmware { code: u16, subcode: u8 } => "firmware fault, code {code:#x} subcode {subcode:#x}",
        /// A firmware state no MFI firmware reports ("Unknown state").
        UnknownState { status: u32 } => "unknown firmware state (status {status:#010x})",
        /// A command completed with a non-OK MFI status.
        Command { cmd: u8, status: MfiStatus } => "MFI command {cmd:#04x} failed: {status}",
        /// A DCMD completed with a non-OK MFI status.
        Dcmd { opcode: u32, status: MfiStatus } => "DCMD {opcode:#010x} failed: {status}",
        /// The adapter was stopped (`megaraid_sas_kill_hba()`, `MFI_STOP_ADP`)
        /// and takes no more commands.
        Killed => "adapter stopped (killed)",
        /// A reply queue producer index outside the queue: the queue memory
        /// is not what the firmware was given.
        ReplyQueue { producer: u32 } => "reply queue producer {producer} out of range",
    }
}
