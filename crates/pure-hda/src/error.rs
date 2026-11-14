//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Linux's HDA stack logs and
//! degrades (polling mode, single-command mode, bus reset); the equivalent
//! decisions here live in [`crate::ctrl`] and surface as these values so
//! the caller sees which fallback was taken and why.

use pure_hw::{RingError, Timeout, WaitError};

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait on the controller or a codec elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: the controller is no longer answering
    /// on the bus (Linux: `CORBWP == 0xffff` / `RIRBWP == 0xffff`,
    /// "controller likely turned to D3").
    ControllerGone,
    /// A codec did not answer a verb within Linux's bound after every
    /// fallback Linux has (polling mode, then single-command mode);
    /// `snd_hdac_bus_get_response` returned `-EIO`. The controller has
    /// been switched to single-command mode for the verbs that follow
    /// (unless [`crate::ctrl::Config::single_cmd`] forbids it).
    NoResponse {
        /// Codec address.
        cad: u8,
        /// The verb that went unanswered (`bus->last_cmd[addr]`).
        last_cmd: u32,
    },
    /// The controller is not ready after a link reset (`GCTL` reads zero;
    /// `snd_hdac_bus_reset_link`: "controller not ready!", `-EBUSY`).
    NotReady,
    /// `STATESTS` reported no codecs after the link reset
    /// (`azx_first_init`: "no codecs found!"; `azx_probe_codecs`: "no codecs
    /// initialized", `-ENXIO`).
    NoCodecs,
    /// A codec's node tree is not one this driver can work with
    /// (`snd_hdac_device_init`: "no AFG or MFG node found", -ENODEV;
    /// `snd_hdac_refresh_widgets`: "cannot read sub nodes").
    BadCodec {
        /// Codec address.
        cad: u8,
        /// What was wrong.
        reason: BadCodec,
    },
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `CORBRP.RST` to read set after writing it (`azx_clear_corbrp` "CORB reset timeout#1").
    CorbRpResetSet,
    /// `CORBRP` to read zero after clearing the reset bit ("CORB reset timeout#2").
    CorbRpResetClear,
    /// `RIRBCTL.DMA_EN` to clear after disabling it (`hdac_wait_for_cmd_dmas`).
    RirbDmaStop,
    /// `CORBCTL.RUN` to clear after disabling it (`hdac_wait_for_cmd_dmas`).
    CorbDmaStop,
    /// `GCTL.CRST` to read zero: the link entered reset (`snd_hdac_bus_enter_link_reset`).
    LinkResetEnter,
    /// `GCTL` to read non-zero: the link left reset (`snd_hdac_bus_exit_link_reset`).
    LinkResetExit,
    /// A codec's response in the RIRB (`snd_hdac_bus_get_response_rirb`, 1 s).
    Response {
        /// Codec address.
        cad: u8,
    },
    /// `IRS.BUSY` to clear before an immediate command (`azx_single_send_cmd`).
    ImmediateBusy,
    /// `IRS.VALID` to set after an immediate command (`azx_single_wait_for_response`).
    ImmediateValid,
    /// `SD_CTL.SRST` to read set (`snd_hdac_stream_reset`).
    StreamResetSet,
    /// `SD_CTL.SRST` to read clear (`snd_hdac_stream_reset`).
    StreamResetClear,
    /// `SD_FIFOSIZE` to become non-zero after `SD_FORMAT` (`snd_hdac_stream_setup`).
    FifoSize,
    /// Every started stream's FIFO to become ready (`snd_hdac_stream_sync`).
    FifoReady,
    /// Every stopped stream's `RUN` bit to clear (`snd_hdac_stream_sync`).
    StreamsStopped,
    /// A node's actual power state to reach the requested one
    /// (`snd_hdac_sync_power_state`).
    PowerState {
        /// Codec address.
        cad: u8,
        /// Node id.
        nid: u8,
    },
    /// `ML_LCTL.CPA` to follow `SPA` (`intel_ml_lctl_set_power`).
    LinkPower,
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

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too short for its purpose.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A buffer's bus address is not aligned as the spec requires.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A verb field out of range (`snd_hdac_make_cmd`: "out of range cmd").
    Verb,
    /// A codec address above 15 or not present in the codec mask.
    CodecAddress(u8),
    /// A stream index at or above the controller's stream count.
    StreamIndex(u8),
    /// A stream tag outside 1..=15.
    StreamTag(u8),
    /// The format word is not one the controller or codec accepts
    /// (`snd_hdac_stream_format` returned 0).
    Format,
    /// Buffer and period sizes do not describe a cyclic buffer: zero sizes,
    /// a period larger than the buffer, a buffer not a multiple of the
    /// period, or more periods than `AZX_MAX_FRAG`.
    PeriodGeometry {
        /// Buffer bytes.
        buffer: u32,
        /// Period bytes.
        period: u32,
    },
    /// The segments do not cover the buffer.
    SegmentsTooShort {
        /// Bytes the buffer needs.
        need: u32,
        /// Bytes the segments supply.
        have: u64,
    },
    /// A BDL entry would start at an address that is not sample (4-byte) aligned.
    SegmentMisaligned,
    /// The BDL would need more entries than fit
    /// (`snd_hdac_stream_setup_bdle`: "Too many BDL entries").
    TooManyBdlEntries,
    /// A node id this codec does not have.
    Nid(u8),
    /// A path index this parse did not produce.
    PathIndex(u8),
}

/// What this driver does not implement or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The PCI id is on `driver_denylist` ("Skipping the device on the denylist").
    Denylisted,
    /// `GCAP` reports no streams and the driver type has no fallback count.
    NoStreams,
    /// The stream direction has no free descriptor.
    NoFreeStream,
    /// The codec has no output path the scoped parser understands.
    NoOutputPath,
    /// The codec has no input path the scoped parser understands.
    NoInputPath,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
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

impl Error {
    /// Map a `wait_bit`/`wait_field` failure: all ones is the controller
    /// gone, a timeout names what was polled.
    #[inline]
    #[must_use]
    pub const fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Gone => Error::ControllerGone,
            WaitError::Timeout(t) => Error::Timeout {
                waiting_for: what,
                timeout: t,
            },
        }
    }
    /// A timeout error for `what`.
    #[inline]
    #[must_use]
    pub const fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("controller not responding (register reads all ones)")
            }
            Error::NoResponse { cad, last_cmd } => {
                write!(
                    f,
                    "no response from codec #{cad} (last cmd={last_cmd:#010x})"
                )
            }
            Error::NotReady => f.write_str("controller not ready after link reset"),
            Error::NoCodecs => f.write_str("no codecs found"),
            Error::BadCodec { cad, reason } => write!(f, "codec #{cad} unusable: {reason:?}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::CorbRpResetSet => f.write_str("CORBRP.RST to set"),
            Wait::CorbRpResetClear => f.write_str("CORBRP to clear after reset"),
            Wait::RirbDmaStop => f.write_str("RIRBCTL.DMA_EN to clear"),
            Wait::CorbDmaStop => f.write_str("CORBCTL.RUN to clear"),
            Wait::LinkResetEnter => f.write_str("GCTL.CRST to clear (link reset entered)"),
            Wait::LinkResetExit => f.write_str("GCTL.CRST to set (link reset left)"),
            Wait::Response { cad } => write!(f, "a response from codec #{cad}"),
            Wait::ImmediateBusy => f.write_str("IRS.ICB to clear"),
            Wait::ImmediateValid => f.write_str("IRS.IRV to set"),
            Wait::StreamResetSet => f.write_str("SD_CTL.SRST to set"),
            Wait::StreamResetClear => f.write_str("SD_CTL.SRST to clear"),
            Wait::FifoSize => f.write_str("SD_FIFOSIZE to become non-zero"),
            Wait::FifoReady => f.write_str("SD_STS.FIFORDY on every started stream"),
            Wait::StreamsStopped => f.write_str("SD_CTL.RUN to clear on every stopped stream"),
            Wait::PowerState { cad, nid } => {
                write!(f, "codec #{cad} node {nid:#x} to reach its power state")
            }
            Wait::LinkPower => f.write_str("ML_LCTL.CPA to follow SPA"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer too small: need {need} bytes, have {have}")
            }
            Invalid::BufferMisaligned { align } => write!(f, "buffer not {align}-byte aligned"),
            Invalid::Verb => f.write_str("verb field out of range"),
            Invalid::CodecAddress(c) => write!(f, "codec address {c} not usable"),
            Invalid::StreamIndex(i) => write!(f, "stream index {i} out of range"),
            Invalid::StreamTag(t) => write!(f, "stream tag {t} outside 1..=15"),
            Invalid::Format => f.write_str("unsupported stream format"),
            Invalid::PeriodGeometry { buffer, period } => {
                write!(f, "bad buffer/period geometry: {buffer}/{period} bytes")
            }
            Invalid::SegmentsTooShort { need, have } => {
                write!(f, "segments supply {have} bytes, buffer needs {need}")
            }
            Invalid::SegmentMisaligned => f.write_str("segment not 4-byte aligned"),
            Invalid::TooManyBdlEntries => f.write_str("too many BDL entries"),
            Invalid::Nid(n) => write!(f, "no such node {n:#x}"),
            Invalid::PathIndex(i) => write!(f, "no such path {i}"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::Denylisted => f.write_str("device is on the driver denylist"),
            Unsupported::NoStreams => f.write_str("controller reports no streams"),
            Unsupported::NoFreeStream => f.write_str("no free stream descriptor"),
            Unsupported::NoOutputPath => f.write_str("no parseable output path"),
            Unsupported::NoInputPath => f.write_str("no parseable input path"),
        }
    }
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

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
