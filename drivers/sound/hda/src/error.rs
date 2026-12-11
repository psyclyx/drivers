//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Linux's HDA stack logs and
//! degrades (polling mode, single-command mode, bus reset); the equivalent
//! decisions live in [`crate::ctrl`] and surface as these values so the
//! caller sees which fallback was taken and why
//! ([`Fault::NoResponse`] carries the [`Escalation`]).

use hw::RingError;

pub use crate::ctrl::Escalation;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `CORBRP.RST` to read set after writing it (`azx_clear_corbrp` "CORB reset timeout#1").
        CorbRpResetSet => "CORBRP.RST to set",
        /// `CORBRP` to read zero after clearing the reset bit ("CORB reset timeout#2").
        CorbRpResetClear => "CORBRP to clear after reset",
        /// `RIRBCTL.DMA_EN` to clear after disabling it (`hdac_wait_for_cmd_dmas`).
        RirbDmaStop => "RIRBCTL.DMA_EN to clear",
        /// `CORBCTL.RUN` to clear after disabling it (`hdac_wait_for_cmd_dmas`).
        CorbDmaStop => "CORBCTL.RUN to clear",
        /// `GCTL.CRST` to read zero: the link entered reset (`snd_hdac_bus_enter_link_reset`).
        LinkResetEnter => "GCTL.CRST to clear (link reset entered)",
        /// `GCTL` to read non-zero: the link left reset (`snd_hdac_bus_exit_link_reset`).
        LinkResetExit => "GCTL.CRST to set (link reset left)",
        /// A codec's response in the RIRB at the fast polling-mode rate,
        /// before Linux's "too slow response" switch to 2 ms polls.
        ResponseFast { cad: u8 } => "a fast response from codec #{cad}",
        /// A codec's response in the RIRB (`snd_hdac_bus_get_response_rirb`, 1 s).
        Response { cad: u8 } => "a response from codec #{cad}",
        /// `IRS.BUSY` to clear before an immediate command (`azx_single_send_cmd`).
        ImmediateBusy => "IRS.ICB to clear",
        /// `IRS.VALID` to set after an immediate command (`azx_single_wait_for_response`).
        ImmediateValid => "IRS.IRV to set",
        /// `SD_CTL.SRST` to read set (`snd_hdac_stream_reset`).
        StreamResetSet => "SD_CTL.SRST to set",
        /// `SD_CTL.SRST` to read clear (`snd_hdac_stream_reset`).
        StreamResetClear => "SD_CTL.SRST to clear",
        /// `SD_FIFOSIZE` to become non-zero after `SD_FORMAT` (`snd_hdac_stream_setup`).
        FifoSize => "SD_FIFOSIZE to become non-zero",
        /// Every started stream's FIFO to become ready (`snd_hdac_stream_sync`).
        FifoReady => "SD_STS.FIFORDY on every started stream",
        /// Every stopped stream's `RUN` bit to clear (`snd_hdac_stream_sync`).
        StreamsStopped => "SD_CTL.RUN to clear on every stopped stream",
        /// A node's actual power state to reach the requested one
        /// (`snd_hdac_sync_power_state`).
        PowerState { cad: u8, nid: u8 } => "codec #{cad} node {nid:#x} to reach its power state",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the spec requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A verb field out of range (`snd_hdac_make_cmd`: "out of range cmd").
        Verb => "verb field out of range",
        /// A codec address above 15 or not present in the codec mask.
        CodecAddress(u8) => "codec address {} not usable",
        /// A stream index at or above the controller's stream count.
        StreamIndex(u8) => "stream index {} out of range",
        /// A stream tag outside 1..=15.
        StreamTag(u8) => "stream tag {} outside 1..=15",
        /// The format word is not one the controller or codec accepts
        /// (`snd_hdac_stream_format` returned 0).
        Format => "unsupported stream format",
        /// Buffer and period sizes do not describe a cyclic buffer: zero
        /// sizes, a period larger than the buffer, a buffer not a multiple
        /// of the period, or more periods than `AZX_MAX_FRAG`.
        PeriodGeometry { buffer: u32, period: u32 } => "bad buffer/period geometry: {buffer}/{period} bytes",
        /// The segments do not cover the buffer.
        SegmentsTooShort { need: u32, have: u64 } => "segments supply {have} bytes, buffer needs {need}",
        /// A BDL entry would start at an address that is not sample (4-byte) aligned.
        SegmentMisaligned => "segment not 4-byte aligned",
        /// The BDL would need more entries than fit
        /// (`snd_hdac_stream_setup_bdle`: "Too many BDL entries").
        TooManyBdlEntries => "too many BDL entries",
        /// A node id this codec does not have.
        Nid(u8) => "no such node {:#x}",
        /// A path index this parse did not produce.
        PathIndex(u8) => "no such path {}",
    }

    /// What this driver does not implement or the device does not offer.
    pub enum Unsupported {
        /// The PCI function is on `driver_denylist` ("Skipping the device on the denylist").
        Denylisted => "device is on the driver denylist",
        /// `GCAP` reports no streams and the driver type has no fallback count.
        NoStreams => "controller reports no streams",
        /// The stream direction has no free descriptor.
        NoFreeStream => "no free stream descriptor",
        /// The codec has no output path the scoped parser understands.
        NoOutputPath => "no parseable output path",
        /// The codec has no input path the scoped parser understands.
        NoInputPath => "no parseable input path",
    }

    /// What the controller or a codec did wrong.
    pub enum Fault {
        /// A codec did not answer a verb within Linux's bound
        /// (`snd_hdac_bus_get_response` returned `-EIO`). `escalation` is
        /// the recovery step the timeout called for: with
        /// [`Recovery::Linux`](crate::ctrl::Recovery) the last one taken
        /// (`SingleCmd`: the verbs that follow use the immediate interface;
        /// `GiveUp`: none left), with `Recovery::Manual` the one the caller
        /// takes next ([`Controller::recover`](crate::ctrl::Controller::recover)).
        NoResponse { cad: u8, last_cmd: u32, escalation: Escalation } =>
            "no response from codec #{cad} (last cmd {last_cmd:#010x}; {escalation})",
        /// The controller is not ready after a link reset (`GCTL` reads zero;
        /// `snd_hdac_bus_reset_link`: "controller not ready!", `-EBUSY`).
        NotReady => "controller not ready after link reset",
        /// `STATESTS` reported no codecs after the link reset
        /// (`azx_probe_codecs`: "no codecs initialized", `-ENXIO`).
        NoCodecs => "no codecs found",
        /// A codec's node tree is not one this driver can work with
        /// (`snd_hdac_device_init`: "no AFG or MFG node found", -ENODEV;
        /// `snd_hdac_refresh_widgets`: "cannot read sub nodes").
        BadCodec { cad: u8, reason: BadCodec } => "codec #{cad} unusable: {reason}",
    }
}

/// Why a codec could not be used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BadCodec {
    /// The root node's parameters read as all ones.
    NoAnswer,
    /// No audio or modem function group among the root's sub-nodes.
    NoFunctionGroup,
    /// The function group reports zero or more than 254 widgets, or a
    /// start node id of zero.
    BadNodeCount,
    /// More widgets than the caller's storage holds.
    TooManyWidgets {
        /// Widgets reported.
        count: u16,
        /// Storage capacity.
        capacity: usize,
    },
}

impl core::fmt::Display for BadCodec {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            BadCodec::NoAnswer => f.write_str("root node does not answer"),
            BadCodec::NoFunctionGroup => f.write_str("no AFG or MFG node found"),
            BadCodec::BadNodeCount => f.write_str("cannot read sub nodes for the function group"),
            BadCodec::TooManyWidgets { count, capacity } => {
                write!(f, "{count} widgets, storage holds {capacity}")
            }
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
