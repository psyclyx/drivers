//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux reports these as errnos (`-EIO` for almost every firmware
//! failure, with `hw->adminq.sq_last_status` on the side) and a debug
//! line. Here the firmware's return code, the opcode and what the driver
//! was doing travel in the error.

use hw::RingError;

use crate::ctrl::State;
use crate::wire::ddp::PkgError;
use crate::wire::sched::TopoError;
use libie::AqRc;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `PFGEN_CTRL.PFSWR` to self-clear (`ice_pf_reset()`).
        PfReset => "PFGEN_CTRL.PFSWR to clear (PF reset)",
        /// `GLGEN_RSTAT.DEVSTATE` to read active (`ice_check_reset()`).
        DeviceActive => "GLGEN_RSTAT.DEVSTATE to read active (global reset done)",
        /// `GLNVM_ULD` reset-time loads (`ice_check_reset()`).
        ResetLoads => "GLNVM_ULD reset loads done",
        /// A control queue command to complete (`ice_sq_done()`).
        Command { opcode: u16 } => "control queue command {opcode:#06x} to complete",
        /// The admin queue to come up after a firmware critical error
        /// (`ice_init_all_ctrlq()`'s retry ladder).
        AdminQueueInit => "the admin queue to initialise",
        /// A firmware resource held by another function (`ice_acquire_res()`).
        Resource { id: u16 } => "firmware resource {id} to be released by its owner",
        /// `QRX_CTRL.QENA_STAT` to follow `QENA_REQ` (`ice_pf_rxq_wait()`).
        RxQueue { queue: u16 } => "QRX_CTRL.QENA_STAT of Rx queue {queue}",
        /// `GL_MNG_FWSM.FW_LOADING` to clear (`ice_wait_fw_load()`).
        PhyFirmware => "GL_MNG_FWSM.FW_LOADING to clear (PHY firmware)",
        /// Releasing a resource (`ice_release_res()` retries on `-EIO`).
        ReleaseResource => "a firmware resource release",
        /// Queue shutdown on unload (`ice_aq_q_shutdown()`; ignored).
        QueueShutdown => "admin queue shutdown",
        /// Reading the VLAN mode after the package (`ice_cache_vlan_mode()`; a
        /// failure reads as single VLAN mode).
        VlanMode => "the VLAN mode",
        /// RSS configuration of a new VSI (`ice_vsi_cfg_rss_lut_key()`; ignored).
        RssConfig => "the RSS table and key",
        /// Link setup at probe (`ice_init_link()`; ignored).
        LinkInit => "the PHY configuration",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A ring length outside 64..=max or not a multiple of 32
        /// (`ICE_MIN_NUM_DESC`, `ICE_MAX_NUM_DESC_*`, `ICE_REQ_DESC_MULTIPLE`).
        RingSize(u32) => "ring of {} descriptors (64.., multiple of 32)",
        /// A buffer too small.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A ring not 128-byte aligned (contexts take the base in 128-byte units).
        BufferMisaligned { align: u64 } => "ring buffer not {align}-byte aligned",
        /// A control queue geometry the registers cannot express (length
        /// 2..=1023, buffers up to 4096 bytes).
        QueueGeometry { len: u16, buf: u16 } => "control queue of {len} descriptors with {buf}-byte buffers",
        /// A command buffer larger than the send queue's.
        CommandBuffer { len: usize, max: usize } => "command buffer of {len} bytes (at most {max})",
        /// Another command is in flight (the send queue takes one at a time).
        CommandInFlight => "a control queue command is already in flight",
        /// The control queue is not started.
        QueueDown => "control queue not started",
        /// The operation needs another lifecycle state.
        NotReady { state: State } => "not allowed in state {state:?}",
        /// A queue index outside what the function owns.
        QueueIndex(u16) => "no queue {}",
        /// An MSI-X vector outside what the function owns.
        VectorIndex(u16) => "no MSI-X vector {}",
        /// A transmit with no bytes.
        EmptyFrame => "empty frame",
        /// Header lengths the Tx offsets cannot express.
        Offsets { l2: u16, l3: u16, l4: u16 } => "header lengths {l2}/{l3}/{l4}",
        /// A TSO payload too long for `TSO_LEN`, or an MSS below 64.
        Tso { len: u32, mss: u16 } => "TSO of {len} bytes, MSS {mss}",
        /// An Rx buffer size the context cannot express (128-byte units to 16 KiB - 128).
        RxBufferSize(u32) => "Rx buffer of {} bytes",
        /// The package is malformed.
        Package { why: PkgError } => "DDP package: {why}",
        /// More queues than one queue group holds.
        TooManyQueues { want: u16, max: u16 } => "{want} queues (one queue group holds {max})",
        /// No such filter slot.
        FilterSlot(usize) => "no filter slot {}",
        /// An RSS table of the wrong size for its type (`__ice_aq_get_set_rss_lut()`).
        RssTable { want: usize, have: usize } => "RSS table of {have} entries (the table holds {want})",
        /// RSS is off: no package (safe mode) or no RSS capability.
        RssDisabled => "RSS is not enabled",
    }

    /// What this driver does not do (README, known gaps).
    pub enum Unsupported {
        /// A device id `ice_set_mac_type()` does not know.
        MacType => "device id not an E800 MAC",
        /// The NVM is in blank programming mode (`ice_init_nvm()`).
        BlankNvm => "NVM in blank programming mode",
        /// Firmware speaks a newer major API (`ice_aq_ver_check()`).
        FirmwareApi { major: u8, minor: u8 } => "firmware API {major}.{minor} newer than this driver",
        /// A scheduler with a layer count Linux does not build on.
        SchedLayers(u16) => "Tx scheduler with {} layers",
        /// No software entry point in the default topology.
        NoEntryPoint => "Tx scheduler without a software entry point",
        /// The media is not supported in strict mode (`ice_phy_cfg()`: `-EPERM`).
        Media => "the port's media is not supported",
    }

    /// Faults the device or its firmware reports.
    pub enum Fault {
        /// Firmware completed a command with an error (`sq_last_status`).
        Command { opcode: u16, rc: AqRc } => "firmware failed command {opcode:#06x}: {rc}",
        /// Firmware flagged the control queue critical (`*_ATQCRIT`/`*_ARQCRIT`).
        QueueCritical => "control queue critical error",
        /// The send queue head is past the ring (`ice_sq_send_cmd()`: "head overrun").
        HeadOverrun { head: u32 } => "control queue head {head} past the ring",
        /// The send queue has no free descriptor (`ice_sq_send_cmd()`: `-ENOSPC`).
        QueueFull => "control send queue full",
        /// The ring base did not read back (`ice_cfg_cq_regs()`).
        QueueConfig => "control queue base register did not take",
        /// A response longer than its buffer ("Return len > than buf len").
        ResponseTooLong { len: u16, max: u16 } => "response of {len} bytes for a {max}-byte buffer",
        /// An event received with `ERR` (`ice_clean_rq_elem()`).
        EventError { opcode: u16, rc: AqRc } => "event {opcode:#06x} with error {rc}",
        /// The firmware's answer contradicts itself.
        Protocol { opcode: u16 } => "unexpected answer to command {opcode:#06x}",
        /// No physical port in the switch configuration.
        NoPort => "no physical port in the switch configuration",
        /// Firmware reports no valid LAN MAC address.
        NoMacAddress => "no valid LAN MAC address",
        /// A bad default topology (`ice_sched_init_port()`).
        Topology { why: TopoError } => "default Tx topology: {why:?}",
        /// The package download failed (`ice_map_aq_err_to_ddp_state()`).
        PackageDownload { rc: AqRc, offset: u32, info: u32 } =>
            "package download failed: {rc} at offset {offset:#x} (info {info:#x})",
        /// The package does not match the NVM's (`ICE_DDP_PKG_FW_MISMATCH`).
        PackageMismatch => "package incompatible with the NVM",
        /// Firmware runs an unsupported package (`ICE_DDP_PKG_ALREADY_LOADED_NOT_SUPPORTED`).
        PackageNotSupported => "an unsupported package is active",
        /// A reset left the device not ready (`ice_check_reset()`: `-EIO`).
        ResetFailed => "reset did not complete",
        /// No media: a medialess port cannot be configured (`-ENOMEDIUM`).
        NoMedia => "no media on the port",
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

// The control queue (`libie::cq`) reports in this vocabulary.
impl From<libie::Wait> for Wait {
    fn from(w: libie::Wait) -> Self {
        match w {
            libie::Wait::Command { opcode } => Self::Command { opcode },
        }
    }
}

impl From<libie::Invalid> for Invalid {
    fn from(i: libie::Invalid) -> Self {
        match i {
            libie::Invalid::QueueGeometry { len, buf } => Self::QueueGeometry { len, buf },
            libie::Invalid::BufferTooSmall { need, have } => Self::BufferTooSmall { need, have },
            libie::Invalid::BufferMisaligned { align } => Self::BufferMisaligned { align },
            libie::Invalid::CommandBuffer { len, max } => Self::CommandBuffer { len, max },
            libie::Invalid::CommandInFlight => Self::CommandInFlight,
            libie::Invalid::QueueDown => Self::QueueDown,
        }
    }
}

impl From<libie::Fault> for Fault {
    fn from(f: libie::Fault) -> Self {
        match f {
            libie::Fault::Command { opcode, rc } => Self::Command { opcode, rc },
            libie::Fault::Critical => Self::QueueCritical,
            libie::Fault::HeadOverrun { head } => Self::HeadOverrun { head },
            libie::Fault::QueueFull => Self::QueueFull,
            libie::Fault::QueueConfig => Self::QueueConfig,
            libie::Fault::ResponseTooLong { len, max } => Self::ResponseTooLong { len, max },
            libie::Fault::Event { opcode, rc } => Self::EventError { opcode, rc },
        }
    }
}

impl From<PkgError> for Invalid {
    fn from(why: PkgError) -> Self {
        Invalid::Package { why }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::error::Kind;
    use std::string::ToString;

    #[test]
    fn rows_classify_and_print() {
        let e: Error = Fault::Command {
            opcode: 0x0210,
            rc: AqRc::Enospc,
        }
        .into();
        assert_eq!(e.kind(), Kind::Device);
        assert!(e.to_string().contains("0x0210"));
        assert!(e.to_string().contains("ENOSPC"));
        let e: Error = Invalid::from(PkgError::NoSegments).into();
        assert_eq!(e.kind(), Kind::Invalid);
        let e: Error = Unsupported::BlankNvm.into();
        assert_eq!(e.kind(), Kind::Unsupported);
    }
}
