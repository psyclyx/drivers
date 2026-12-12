//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux reports i40e failures as errnos plus `hw->aq.asq_last_status`
//! (the firmware's `enum libie_aq_err`), and decides at each call site
//! whether a firmware error is fatal. Here a firmware error is
//! [`Fault::Admin`] with the opcode and the return code, and the
//! controller's methods say which ones they tolerate.

use hw::RingError;

use libie::AqRc;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `GLGEN_RSTAT.DEVSTATE` to clear: a global reset in progress
        /// (`i40e_pf_reset()`, `i40e_poll_globr()`).
        GlobalReset => "GLGEN_RSTAT.DEVSTATE to clear (global reset)",
        /// `GLNVM_ULD` core and global configuration done (`i40e_pf_reset()`).
        FirmwareReady => "GLNVM_ULD core and global done (firmware ready)",
        /// `PFGEN_CTRL.PFSWR` to self-clear (`i40e_pf_reset()`).
        PfReset => "PFGEN_CTRL.PFSWR to self-clear (PF reset)",
        /// A PF reset to succeed, retried (`i40e_pf_loop_reset()`).
        PfResetRetry => "PF reset to succeed (retried)",
        /// Firmware to write back an Admin Queue command
        /// (`i40e_asq_send_command()`: `ATQH` reaching the tail).
        AdminCommand { opcode: u16 } => "admin command {opcode:#06x} write-back",
        /// Firmware to answer the first command after the queues are set
        /// up (`i40e_init_adminq()`'s retried `get_version`).
        AdminReady => "firmware to answer get_version (admin queue ready)",
        /// The NVM resource to be granted (`i40e_acquire_nvm()`).
        NvmResource => "NVM resource ownership",
        /// The NVM resource release to be accepted (`i40e_release_nvm()`).
        NvmRelease => "NVM resource release",
        /// `GLNVM_SRCTL.DONE` (`i40e_poll_sr_srctl_done_bit()`).
        SrctlDone => "GLNVM_SRCTL.DONE (shadow RAM read)",
        /// `QENA_REQ` and `QENA_STAT` to agree before a change
        /// (`i40e_control_tx_q()`, `i40e_control_rx_q()`).
        QueueSettle => "QENA_REQ and QENA_STAT to agree",
        /// `QTX_ENA.QENA_STAT` to follow the request (`i40e_pf_txq_wait()`).
        TxQueueEnable => "QTX_ENA.QENA_STAT to follow the request",
        /// `QRX_ENA.QENA_STAT` to follow the request (`i40e_pf_rxq_wait()`).
        RxQueueEnable => "QRX_ENA.QENA_STAT to follow the request",
        /// A link event to arrive on the receive queue.
        LinkEvent => "a link event on the admin receive queue",
        /// Firmware to stop answering `EAGAIN` to an Rx-control register
        /// command (`i40e_read_rx_ctl()`, `i40e_write_rx_ctl()`: five retries
        /// a millisecond apart, then the register itself).
        RxCtl => "Rx control register access through firmware",
        /// The RSS key, table and hash enables (`i40e_pf_config_rss()`, whose
        /// result `i40e_setup_pf_switch()` ignores).
        RssConfig => "RSS configuration",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A LAN ring must hold a multiple of 32 descriptors between 64
        /// and the MAC's maximum (`I40E_MIN_NUM_DESCRIPTORS`,
        /// `I40E_MAX_NUM_DESCRIPTORS(_XL710)`, `I40E_REQ_DESCRIPTOR_MULTIPLE`).
        RingSize(u32) => "ring of {} descriptors (64.., multiple of 32)",
        /// An Admin Queue geometry the registers cannot hold (rings of
        /// 2..=1023 descriptors, buffers of 1..=4096 bytes).
        AqGeometry { len: u16, buf: u16 } =>
            "admin queue of {len} descriptors with {buf}-byte buffers (2..=1023, 1..=4096)",
        /// An Admin Queue buffer size firmware rejects (1..=4096).
        AqBufferSize(u32) => "admin queue buffer of {} bytes (1..=4096)",
        /// A buffer is too small.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer is misaligned.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// An indirect command buffer longer than the queue's buffers.
        AdminBufferTooLong { len: usize, max: u16 } =>
            "indirect buffer of {len} bytes (at most {max})",
        /// A queue index outside the PF's allocation.
        QueueIndex(u16) => "no queue {}",
        /// An MSI-X vector outside the PF's allocation.
        VectorIndex(u16) => "no MSI-X vector {}",
        /// More queues than the HMC can hold (`i40e_init_lan_hmc()`: `-EINVAL`).
        HmcObjects { requested: u32, max: u32 } =>
            "{requested} HMC queue contexts requested, {max} available",
        /// A transmit with no bytes.
        EmptyFrame => "empty frame",
        /// A TSO payload longer than the 18-bit `TSO_LEN`.
        PayloadTooLong(u32) => "payload of {} bytes exceeds TSO_LEN",
        /// An Rx buffer size the context cannot express (128-byte units,
        /// up to 16 KiB - 128).
        RxBufferSize(u32) => "Rx buffer of {} bytes (128-byte multiples, < 16 KiB)",
        /// An NVM read outside the shadow RAM (`i40e_read_nvm_aq()`).
        NvmRange { offset: u32, words: u32, size: u32 } =>
            "NVM words {offset:#x}+{words} outside a {size}-word shadow RAM",
        /// A command while another is outstanding on the send queue (the
        /// queue runs one command at a time, as Linux's `asq_mutex` does).
        AdminBusy => "an admin command is already outstanding",
        /// An RSS lookup table of the wrong length (`i40e_config_rss_reg()`:
        /// `-EINVAL` unless it is the PF table's size).
        RssLut { len: usize, want: usize } => "RSS lookup table of {len} entries (the table holds {want})",
        /// RSS over no queues, or more than the VSI has (`i40e_pf_config_rss()`:
        /// `-EINVAL` for 0).
        RssQueues(u16) => "RSS over {} queues",
        /// The step needs an earlier one (admin queue, HMC, switch).
        NotReady(Step) => "{} not done yet",
    }

    /// What this driver does not do (README, known gaps).
    pub enum Unsupported {
        /// An id Linux's table maps to no known MAC (`I40E_MAC_GENERIC`).
        MacGeneric => "unknown i40e MAC",
        /// Firmware speaks a newer major API (`i40e_init_adminq()`:
        /// "the NVM image is newer than expected").
        ApiVersion { major: u16, minor: u16 } => "firmware API {major}.{minor}",
        /// Blank NVM programming mode (`i40e_init_nvm()`).
        BlankNvm => "blank NVM programming mode",
        /// Firmware is in recovery mode after repeated EMP resets
        /// (`i40e_check_fw_empr()`, `i40e_check_recovery_mode()`).
        RecoveryMode => "firmware recovery mode",
    }

    /// Faults the device or its firmware reports.
    pub enum Fault {
        /// Firmware completed a command with an error
        /// (`hw->aq.asq_last_status`).
        Admin { opcode: u16, rc: AqRc } => "admin command {opcode:#06x} failed: {rc}",
        /// Firmware flagged a queue critical (`ATQLEN.ATQCRIT`, `ARQLEN.ARQCRIT`)
        /// while a command timed out.
        AdminCritical => "admin send queue critical error",
        /// `ATQH` read beyond the ring (`i40e_asq_send_command()`: "head
        /// overrun").
        AdminHeadOverrun { head: u32 } => "admin send queue head overrun at {head}",
        /// Every send-queue slot is still held by firmware (abandoned
        /// commands it never finished; `-ENOSPC`, "queue is full").
        AdminQueueFull => "admin send queue full",
        /// The base address did not read back (`i40e_config_asq_regs()`).
        AdminConfig => "admin queue base address did not read back",
        /// A receive-queue event carried `ERR` (`i40e_clean_arq_element()`).
        AdminEvent { opcode: u16, rc: AqRc } => "admin event {opcode:#06x} with error {rc}",
        /// A response longer than the buffer sent (never with i40e's rule,
        /// which hands back the buffer sent; libie's other rule).
        AdminResponseTooLong { len: u16, max: u16 } =>
            "admin response of {len} bytes for a {max}-byte buffer",
        /// The NVM checksum does not match (`i40e_validate_nvm_checksum()`).
        NvmChecksum { calculated: u16, stored: u16 } =>
            "NVM checksum invalid (calculated {calculated:#06x}, stored {stored:#06x})",
        /// The station address is invalid (`i40e_probe()`: "invalid MAC address").
        InvalidMacAddr { addr: [u8; 6] } => "invalid MAC address {addr:02x?}",
        /// No main VSI in the switch configuration after a reset.
        NoMainVsi => "no main VSI in the switch configuration",
        /// The capability list did not fit even after a retry with
        /// firmware's size (`i40e_get_capabilities()`).
        Capabilities => "capability discovery failed",
    }
}

/// A bring-up step another needs first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// The Admin Queue ([`Controller::init_adminq`](crate::ctrl::Controller::init_adminq)).
    AdminQueue,
    /// Capabilities ([`Controller::discover`](crate::ctrl::Controller::discover)).
    Capabilities,
    /// The LAN HMC ([`Controller::init_hmc`](crate::ctrl::Controller::init_hmc)).
    Hmc,
    /// The main VSI ([`Controller::setup_switch`](crate::ctrl::Controller::setup_switch)).
    Switch,
}

impl core::fmt::Display for Step {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::AdminQueue => "admin queue setup",
            Self::Capabilities => "capability discovery",
            Self::Hmc => "HMC setup",
            Self::Switch => "switch setup",
        })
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

// The Admin Queue (`libie::cq`) reports in this vocabulary.
impl From<libie::Wait> for Wait {
    fn from(w: libie::Wait) -> Self {
        match w {
            libie::Wait::Command { opcode } => Self::AdminCommand { opcode },
        }
    }
}

impl From<libie::Invalid> for Invalid {
    fn from(i: libie::Invalid) -> Self {
        match i {
            libie::Invalid::QueueGeometry { len, buf } => Self::AqGeometry { len, buf },
            libie::Invalid::BufferTooSmall { need, have } => Self::BufferTooSmall { need, have },
            libie::Invalid::BufferMisaligned { align } => Self::BufferMisaligned { align },
            libie::Invalid::CommandBuffer { len, max } => Self::AdminBufferTooLong {
                len,
                max: max as u16,
            },
            libie::Invalid::CommandInFlight => Self::AdminBusy,
            libie::Invalid::QueueDown => Self::NotReady(Step::AdminQueue),
        }
    }
}

impl From<libie::Fault> for Fault {
    fn from(f: libie::Fault) -> Self {
        match f {
            libie::Fault::Command { opcode, rc } => Self::Admin { opcode, rc },
            libie::Fault::Critical => Self::AdminCritical,
            libie::Fault::HeadOverrun { head } => Self::AdminHeadOverrun { head },
            libie::Fault::QueueFull => Self::AdminQueueFull,
            libie::Fault::QueueConfig => Self::AdminConfig,
            libie::Fault::ResponseTooLong { len, max } => Self::AdminResponseTooLong { len, max },
            libie::Fault::Event { opcode, rc } => Self::AdminEvent { opcode, rc },
        }
    }
}

/// The firmware return code, if `e` is a firmware error.
#[must_use]
pub const fn aq_rc(e: &Error) -> Option<AqRc> {
    {
        match e {
            Error::Device(Fault::Admin { rc, .. }) => Some(*rc),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::error::Kind;
    use std::string::ToString;

    #[test]
    fn rows_format_and_classify() {
        let e: Error = Fault::Admin {
            opcode: 0x0212,
            rc: AqRc::Enoent,
        }
        .into();
        assert_eq!(e.kind(), Kind::Device);
        assert_eq!(aq_rc(&e), Some(AqRc::Enoent));
        assert!(e.to_string().contains("0x0212"), "{e}");
        let e: Error = Invalid::NotReady(Step::Hmc).into();
        assert!(e.to_string().contains("HMC"));
        assert_eq!(aq_rc(&Error::Gone), None);
    }
}
