//! Everything that can go wrong, as data.
//!
//! Linux turns most failures into an errno, a `dev_err` and (for a crash)
//! `SOF_FW_CRASHED`; here they are [`Fault`]s with the escalation Linux
//! would take spelled out ([`crate::Escalation`]). A register reading all
//! ones is [`Error::Gone`].

use crate::wire::image::ImageError;
use crate::wire::ipc3::{Abi, PanicCode, WindowError};
use crate::wire::ipc4::Status;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `hda_dsp_ctrl_link_reset(true)`: `GCTL.CRST` to read 0.
        LinkReset => "the HD Audio link to enter reset",
        /// `hda_dsp_ctrl_link_reset(false)`: `GCTL.CRST` to read 1.
        LinkReady => "the HD Audio link to leave reset",
        /// `hda_dsp_core_power_up()`: `ADSPCS.CPA` for the cores.
        CorePowerUp(u8) => "cores {:#x} to power up",
        /// `hda_dsp_core_power_down()`: `ADSPCS.CPA` clear.
        CorePowerDown(u8) => "cores {:#x} to power down",
        /// `hda_dsp_core_reset_enter()`: `ADSPCS.CRST` set.
        CoreReset(u8) => "cores {:#x} to enter reset",
        /// `hda_dsp_core_reset_leave()`: `ADSPCS.CRST` clear.
        CoreUnreset(u8) => "cores {:#x} to leave reset",
        /// `mtl_dsp_pre_fw_run()`: `HFDSSCS.CPA` (and its power down).
        Subsystem => "the DSP subsystem power",
        /// `mtl_dsp_pre_fw_run()`: `HFPWRSTS.DSPHPXPGS`.
        PowerDomain => "the gated DSP-0 power domain",
        /// `mtl_dsp_core_power_up()` / `_down()`: `DSP2CXCTL.CPA`.
        PrimaryCore => "the primary core power",
        /// `mtl_enable_interrupts()`: the interrupt enables to read back.
        IrqEnable => "the DSP interrupt enables to read back",
        /// `cl_init` step "wait for IPC DONE bit from ROM".
        RomAck => "the ROM to acknowledge the purge request",
        /// `cl_init`'s last step: `FSR` at `INIT_DONE` (or `FW_ENTERED`
        /// for an IMR boot).
        RomInit => "the ROM to initialise",
        /// `hda_cl_copy_fw()`: `FSR` at `FW_ENTERED`.
        FwEntered => "the firmware to be entered",
        /// `snd_sof_run_firmware()`'s boot wait: the `FW_READY` message.
        FwReady => "the FW_READY message",
        /// `cl_skl_cldma_wait_interruptible()`: the code-loader DMA's
        /// completion (`ADSPIS.CL_DMA`) for a full buffer (Skylake).
        ClDma => "the code-loader DMA to take a buffer",
        /// `hda_dsp_ipc4_load_library()`: `SD_FIFOSIZE.FIFOS` non-zero after
        /// `LOAD_LIBRARY_PREPARE` (the firmware set the stream up).
        LibraryFifo => "the library stream FIFO to be set up",
        /// `hda_dsp_stream_trigger()` / `hw_params`: `SD_CTL.RUN`.
        StreamRun => "the code-loader stream RUN bit",
        /// `hda_dsp_stream_reset()`: `SD_CTL.SRST`.
        StreamReset => "the code-loader stream reset",
        /// `hda_dsp_wait_d0i3c_done()`: `D0I3C.CIP` clear.
        D0i3 => "the D0i3 command to complete",
        /// The host doorbell to drain before a new message (IPC4
        /// `hda_ipc4_tx_is_busy()`).
        TxBusy => "the host doorbell to drain",
        /// `ipc3_wait_tx_done()` / `ipc4_wait_tx_done()`: the reply
        /// (`ipc_timeout`).
        Reply => "the IPC reply",
    }
    /// Arguments or states the driver rejected.
    pub enum Invalid {
        /// The operation needs the controller probed first.
        NotProbed => "the controller is not probed",
        /// The firmware is not running (not booted, crashed or stopped).
        NotRunning => "the firmware is not running",
        /// A message is already outstanding (one at a time, as Linux's
        /// `tx_mutex`).
        Pending => "an IPC message is already outstanding",
        /// The request is for the other IPC version.
        WrongIpc => "the request does not match the configured IPC version",
        /// A message larger than the mailbox.
        MessageTooLarge { len: usize, max: usize } => "message of {len} bytes, the mailbox holds {max}",
        /// An IPC3 message without a header (`sof_ipc_cmd_hdr`).
        NoHeader => "an IPC3 message needs its 8-byte header",
        /// A buffer too small.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// The firmware payload is too small to describe ("firmware size
        /// must be greater than firmware offset").
        EmptyPayload => "the firmware payload is empty",
        /// The image is for the other IPC version.
        ImageKind => "the image is not for the configured IPC version",
        /// The image did not parse.
        Image(ImageError) => "bad firmware image: {}",
        /// A code-loader BDL entry is not 128-byte aligned (the payload's
        /// size or the buffer's address).
        Unaligned { addr: u64 } => "BDL entry at {addr:#x} is not 128-byte aligned",
        /// The chip has no stream of the direction the loader needs.
        NoStream => "no free host DMA stream",
        /// The DSP is in D0i3: leave it first.
        InD0i3 => "the DSP is in D0i3",
        /// A library id outside `1..max` (`MAX_LIBS_COUNT`, at most 15: the
        /// id lives in bits 15:12 of a module id).
        LibraryId { id: u32, max: u32 } => "library id {id} outside 1..{max}",
    }
    /// What this driver or the device does not offer.
    pub enum Unsupported {
        /// The board does not speak the configured IPC version.
        Ipc => "the board does not support this IPC version",
        /// IPC4 library loading: the platform sets no `load_library`
        /// (Skylake, Kabylake).
        Library => "IPC4 library loading on this platform",
        /// No processing pipe capability: no DSP on this function.
        NoDsp => "no audio DSP (no processing pipe capability)",
        /// More streams than SOF handles ("too many playback streams").
        TooManyStreams => "more than 15 streams of one direction",
        /// The chip has no D0i3 register.
        D0i3 => "D0i3",
        /// IMR boot is not available (first boot, or the firmware does not
        /// persist in D3).
        ImrBoot => "booting from IMR",
    }
    /// What the DSP or the firmware reported.
    pub enum Fault {
        /// `hda_dsp_core_power_up()`: CPA did not follow ("power up core failed").
        PowerUp { adspcs: u32 } => "core power up failed (ADSPCS {adspcs:#010x})",
        /// `hda_dsp_core_reset_enter()`: "reset enter failed".
        ResetEnter { adspcs: u32 } => "core reset enter failed (ADSPCS {adspcs:#010x})",
        /// `hda_dsp_core_reset_leave()`: "reset leave failed".
        ResetLeave { adspcs: u32 } => "core reset leave failed (ADSPCS {adspcs:#010x})",
        /// `hda_dsp_core_run()`: "DSP start core failed".
        CoreStart { adspcs: u32 } => "DSP start core failed (ADSPCS {adspcs:#010x})",
        /// `hda_dsp_core_reset_power_down()`: "dsp core disable fail".
        CoreStillOn { adspcs: u32 } => "DSP core disable failed (ADSPCS {adspcs:#010x})",
        /// IPC3 `FW_READY` from a firmware whose ABI major differs.
        Abi(Abi) => "incompatible firmware ABI {}",
        /// IPC3 `FW_READY` with an unusable window list.
        Windows(WindowError) => "{}",
        /// The firmware panicked (an IPC3 panic doorbell).
        Panic(PanicCode) => "DSP panic: {:?}",
        /// The firmware caught an exception (IPC4 `EXCEPTION_CAUGHT`).
        Exception => "DSP exception caught",
        /// An IPC3 reply with a negative error.
        Ipc3Reply(i32) => "IPC3 reply error {}",
        /// An empty IPC3 reply ("empty reply received").
        EmptyReply => "empty IPC reply",
        /// An IPC3 reply larger than the caller's buffer.
        ReplyTooLarge { size: u32 } => "IPC reply of {size} bytes exceeds the buffer",
        /// An IPC4 reply status ("FW reported error").
        Ipc4Reply(Status) => "FW reported error: {}",
        /// An IPC3 notification with an invalid size.
        BadMessage { size: u32 } => "firmware message of invalid size {size}",
        /// `cl_skl_cldma_wait_interruptible()`: the DMA interrupted without
        /// `HDA_CL_DMA_SD_INT_COMPLETE` ("cldma copy failed").
        ClDma { sts: u8 } => "code-loader DMA failed (SD_STS {sts:#04x})",
        /// `hda_dsp_update_d0i3c_register()`'s paranoia check: "failed to
        /// update D0I3C".
        D0i3Mismatch { d0i3c: u8 } => "failed to update D0I3C ({d0i3c:#04x})",
    }
}

impl From<ImageError> for Error {
    fn from(e: ImageError) -> Self {
        Invalid::Image(e).into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn display_and_kind() {
        assert_eq!(
            Error::from(Fault::CoreStart {
                adspcs: 0x0101_0100
            })
            .to_string(),
            "DSP start core failed (ADSPCS 0x01010100)"
        );
        assert_eq!(
            Error::from(Fault::Ipc4Reply(Status(9))).kind(),
            hw::Kind::Device
        );
        assert!(
            Error::from(Fault::Ipc4Reply(Status(9)))
                .to_string()
                .contains("Specified resource not found")
        );
        assert_eq!(
            Error::from(Unsupported::Library).kind(),
            hw::Kind::Unsupported
        );
        assert_eq!(Error::from(ImageError::NoPayload).kind(), hw::Kind::Invalid);
    }
}
