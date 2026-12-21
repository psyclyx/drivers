//! HFI OX wire identifiers from vidc_hfi.h and vidc_hfi_helper.h.
/// Codec direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Domain {
    /// Raw picture input.
    Encoder = 0x1,
    /// Elementary stream input.
    Decoder = 0x2,
    /// Video post-processing.
    Processor = 0x4,
}
impl Domain {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1 => Self::Encoder,
            0x2 => Self::Decoder,
            0x4 => Self::Processor,
            _ => return None,
        })
    }
}
/// Elementary stream family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Codec {
    /// AVC.
    H264 = 0x2,
    /// MPEG-1 Video.
    Mpeg1 = 0x8,
    /// MPEG-2 Video.
    Mpeg2 = 0x10,
    /// H.265.
    Hevc = 0x2000,
    /// VP9.
    Vp9 = 0x4000,
}
impl Codec {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x2 => Self::H264,
            0x8 => Self::Mpeg1,
            0x10 => Self::Mpeg2,
            0x2000 => Self::Hevc,
            0x4000 => Self::Vp9,
            _ => return None,
        })
    }
}
/// HFI uncompressed pixel format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Color {
    /// 4:2:0 with interleaved CbCr.
    Nv12 = 0x2,
    /// 4:2:0 with interleaved CrCb.
    Nv21 = 0x3,
    /// Four 8-bit components.
    Rgba = 0x10,
    /// Tiled 10-bit 4:2:0.
    Tp10 = 0x4002,
    /// 4:2:0 10-bit samples in 16-bit words.
    P010 = 0x4003,
    /// NV12 with universal bandwidth compression.
    Nv12Ubwc = 0x8002,
    /// 10-bit tiled with compression.
    Tp10Ubwc = 0xc002,
    /// RGBA with compression.
    RgbaUbwc = 0x8010,
}
impl Color {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x2 => Self::Nv12,
            0x3 => Self::Nv21,
            0x10 => Self::Rgba,
            0x4002 => Self::Tp10,
            0x4003 => Self::P010,
            0x8002 => Self::Nv12Ubwc,
            0xc002 => Self::Tp10Ubwc,
            0x8010 => Self::RgbaUbwc,
            _ => return None,
        })
    }
}
/// Firmware-owned and client-facing buffer kinds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Buffer {
    /// Source frame.
    Input = 0x1,
    /// Primary destination.
    Output = 0x2,
    /// Secondary destination.
    Output2 = 0x3,
    /// Persistent session data.
    Persist = 0x4,
    /// Additional persistent session data.
    Persist1 = 0x5,
    /// Working memory.
    Scratch = 0x6,
    /// Additional working memory.
    Scratch1 = 0x7,
    /// Third working area.
    Scratch2 = 0x8,
    /// Reconstructed pictures.
    Recon = 0x9,
    /// Primary destination metadata.
    ExtraOutput = 0xa,
    /// Secondary destination metadata.
    ExtraOutput2 = 0xb,
    /// Source metadata.
    ExtraInput = 0xc,
}
impl Buffer {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1 => Self::Input,
            0x2 => Self::Output,
            0x3 => Self::Output2,
            0x4 => Self::Persist,
            0x5 => Self::Persist1,
            0x6 => Self::Scratch,
            0x7 => Self::Scratch1,
            0x8 => Self::Scratch2,
            0x9 => Self::Recon,
            0xa => Self::ExtraOutput,
            0xb => Self::ExtraOutput2,
            0xc => Self::ExtraInput,
            _ => return None,
        })
    }
    /// Only destination registrations carry a second address.
    pub const fn output(self) -> bool {
        matches!(self, Self::Output | Self::Output2)
    }
    /// Codec-private buffers are registered for the lifetime of a run or session.
    pub const fn internal(self) -> bool {
        matches!(
            self,
            Self::Persist
                | Self::Persist1
                | Self::Scratch
                | Self::Scratch1
                | Self::Scratch2
                | Self::Recon
        )
    }
}
/// Queues to drain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Flush {
    /// Source only.
    Input = 0x100_0001,
    /// Destinations only.
    Output = 0x100_0002,
    /// Both directions.
    All = 0x100_0004,
}
impl Flush {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x100_0001 => Self::Input,
            0x100_0002 => Self::Output,
            0x100_0004 => Self::All,
            _ => return None,
        })
    }
}
/// Session command with only a session ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Action {
    /// Allocate resources.
    Load = 0x21_1001,
    /// Begin processing.
    Start = 0x21_1002,
    /// End processing.
    Stop = 0x21_1003,
    /// Pause processing.
    Suspend = 0x21_1006,
    /// Resume processing.
    Resume = 0x21_1007,
    /// Release resources.
    Release = 0x21_100c,
    /// Close a session.
    End = 0x1_0008,
    /// Abort a session.
    Abort = 0x21_0001,
    /// Continue after a sequence change.
    Continue = 0x21_100d,
}
impl Action {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x21_1001 => Self::Load,
            0x21_1002 => Self::Start,
            0x21_1003 => Self::Stop,
            0x21_1006 => Self::Suspend,
            0x21_1007 => Self::Resume,
            0x21_100c => Self::Release,
            0x1_0008 => Self::End,
            0x21_0001 => Self::Abort,
            0x21_100d => Self::Continue,
            _ => return None,
        })
    }
}
/// Host command identifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Opcode {
    /// Allocate resources.
    Load = 0x21_1001,
    /// Begin processing.
    Start = 0x21_1002,
    /// End processing.
    Stop = 0x21_1003,
    /// Pause processing.
    Suspend = 0x21_1006,
    /// Resume processing.
    Resume = 0x21_1007,
    /// Release resources.
    Release = 0x21_100c,
    /// Close a session.
    End = 0x1_0008,
    /// Abort a session.
    Abort = 0x21_0001,
    /// Continue after a sequence change.
    Continue = 0x21_100d,
    /// Initialize the OX interface.
    Init = 0x1_0001,
    /// Prepare for power collapse.
    Collapse = 0x1_0002,
    /// Echo a cookie.
    Ping = 0x21_0002,
    /// Install a system resource.
    RegisterCache = 0x1_0003,
    /// Release a system resource.
    ReleaseCache = 0x1_0004,
    /// Set a system property.
    SystemSet = 0x1_0005,
    /// Request a system property.
    SystemGet = 0x1_0006,
    /// Create a session.
    Open = 0x1_0007,
    /// Request a session property.
    Get = 0x21_1009,
    /// Set a session property.
    Set = 0x1_1001,
    /// Register buffers.
    Register = 0x1_1002,
    /// Unregister buffers.
    Unregister = 0x21_100b,
    /// Submit source.
    Empty = 0x21_1004,
    /// Supply destination.
    Fill = 0x21_1005,
    /// Flush queues.
    Flush = 0x21_1008,
}
impl Opcode {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x21_1001 => Self::Load,
            0x21_1002 => Self::Start,
            0x21_1003 => Self::Stop,
            0x21_1006 => Self::Suspend,
            0x21_1007 => Self::Resume,
            0x21_100c => Self::Release,
            0x1_0008 => Self::End,
            0x21_0001 => Self::Abort,
            0x21_100d => Self::Continue,
            0x1_0001 => Self::Init,
            0x1_0002 => Self::Collapse,
            0x21_0002 => Self::Ping,
            0x1_0003 => Self::RegisterCache,
            0x1_0004 => Self::ReleaseCache,
            0x1_0005 => Self::SystemSet,
            0x1_0006 => Self::SystemGet,
            0x1_0007 => Self::Open,
            0x21_1009 => Self::Get,
            0x1_1001 => Self::Set,
            0x1_1002 => Self::Register,
            0x21_100b => Self::Unregister,
            0x21_1004 => Self::Empty,
            0x21_1005 => Self::Fill,
            0x21_1008 => Self::Flush,
            _ => return None,
        })
    }
}
/// Firmware response identifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum MessageId {
    /// Allocate resources.
    Load = 0x22_1001,
    /// Begin processing.
    Start = 0x22_1002,
    /// End processing.
    Stop = 0x22_1003,
    /// Pause processing.
    Suspend = 0x22_1004,
    /// Resume processing.
    Resume = 0x22_1005,
    /// Release resources.
    Release = 0x22_100a,
    /// Close a session.
    End = 0x2_0007,
    /// Abort a session.
    Abort = 0x22_0004,
    /// Initialize the OX interface.
    Init = 0x2_0001,
    /// Prepare for power collapse.
    Collapse = 0x2_0002,
    /// Echo a cookie.
    Ping = 0x22_0002,
    /// Release a system resource.
    ReleaseCache = 0x2_0003,
    /// Request a system property.
    SystemGet = 0x2_000a,
    /// Create a session.
    Open = 0x2_0006,
    /// Request a session property.
    Get = 0x22_1009,
    /// Unregister buffers.
    Unregister = 0x22_100c,
    /// Submit source.
    Empty = 0x22_1007,
    /// Supply destination.
    Fill = 0x22_1008,
    /// Flush queues.
    Flush = 0x22_1006,
    /// Report asynchronous session or system events.
    Event = 0x2_1001,
    /// Report idle state.
    Idle = 0x2_0008,
    /// Firmware diagnostic.
    Debug = 0x2_0004,
    /// Firmware coverage.
    Coverage = 0x2_0009,
}
impl MessageId {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x22_1001 => Self::Load,
            0x22_1002 => Self::Start,
            0x22_1003 => Self::Stop,
            0x22_1004 => Self::Suspend,
            0x22_1005 => Self::Resume,
            0x22_100a => Self::Release,
            0x2_0007 => Self::End,
            0x22_0004 => Self::Abort,
            0x2_0001 => Self::Init,
            0x2_0002 => Self::Collapse,
            0x22_0002 => Self::Ping,
            0x2_0003 => Self::ReleaseCache,
            0x2_000a => Self::SystemGet,
            0x2_0006 => Self::Open,
            0x22_1009 => Self::Get,
            0x22_100c => Self::Unregister,
            0x22_1007 => Self::Empty,
            0x22_1008 => Self::Fill,
            0x22_1006 => Self::Flush,
            0x2_1001 => Self::Event,
            0x2_0008 => Self::Idle,
            0x2_0004 => Self::Debug,
            0x2_0009 => Self::Coverage,
            _ => return None,
        })
    }
}
/// Event notification identifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EventId {
    /// System error.
    Fatal = 0x1,
    /// Session error.
    Session = 0x2,
    /// Resolution or stream parameters changed.
    Sequence = 0x100_0003,
    /// Property changed.
    Property = 0x100_0004,
    /// Invalid long-term reference.
    LtrUseFailed = 0x100_0005,
    /// Output lease returned.
    Reference = 0x100_0006,
}
impl EventId {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1 => Self::Fatal,
            0x2 => Self::Session,
            0x100_0003 => Self::Sequence,
            0x100_0004 => Self::Property,
            0x100_0005 => Self::LtrUseFailed,
            0x100_0006 => Self::Reference,
            _ => return None,
        })
    }
}
hw::flags! {
    /// HFI buffer flags. Unknown bits survive parsing.
    pub struct Flags(u32) {
        /// End of stream.
        EOS=0,"HFI_BUFFERFLAG_EOS";
        /// Beginning of stream.
        START=1,"HFI_BUFFERFLAG_STARTTIME";
        /// Suppress presentation.
        DECODE_ONLY=2,"HFI_BUFFERFLAG_DECODEONLY";
        /// Input or output damaged.
        CORRUPT=3,"HFI_BUFFERFLAG_DATACORRUPT";
        /// Complete frame.
        END=4,"HFI_BUFFERFLAG_ENDOFFRAME";
        /// Random access point.
        SYNC=5,"HFI_BUFFERFLAG_SYNCFRAME";
        /// Extradata present.
        EXTRA=6,"HFI_BUFFERFLAG_EXTRADATA";
        /// Codec configuration.
        CONFIG=7,"HFI_BUFFERFLAG_CODECCONFIG";
        /// Timestamp unavailable.
        INVALID_TIME=8,"HFI_BUFFERFLAG_TIMESTAMPINVALID";
        /// Output retained for reference.
        READ_ONLY=9,"HFI_BUFFERFLAG_READONLY";
        /// End of subframe.
        SUBFRAME=10,"HFI_BUFFERFLAG_ENDOFSUBFRAME";
        /// Repeat the previous CVP metadata.
        REPEAT=11,"HFI_BUFFERFLAG_CVPMETADATA_REPEAT";
        /// Sequence boundary.
        END_SEQUENCE=21,"HFI_BUFFERFLAG_EOSEQ";
        /// Macroblock-adaptive frame/field.
        MBAFF=27,"HFI_BUFFER_FLAG_MBAFF";
        /// Clamp converted YUV values.
        CLAMP=28,"HFI_BUFFERFLAG_VPE_YUV_601_709_CSC_CLAMP";
        /// Drop this frame.
        DROP=29,"HFI_BUFFERFLAG_DROP_FRAME";
        /// Transport error indicator.
        TRANSPORT_ERROR=30,"HFI_BUFFERFLAG_TEI";
        /// Stream discontinuity.
        DISCONTINUITY=31,"HFI_BUFFERFLAG_DISCONTINUITY";
    }
}
/// Frame type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Picture {
    /// Intra.
    I = 0x1,
    /// Predicted.
    P = 0x2,
    /// Bidirectional.
    B = 0x4,
    /// Instantaneous decoding refresh.
    Idr = 0x8,
    /// Clean random access.
    Cra = 0x10,
    /// No coded picture.
    Uncoded = 0x7f00_2000,
    /// YUV.
    Raw = 0x7f00_4000,
    /// No picture type.
    Unused = 0x1000_0000,
}
impl Picture {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0x1 => Self::I,
            0x2 => Self::P,
            0x4 => Self::B,
            0x8 => Self::Idr,
            0x10 => Self::Cra,
            0x7f00_2000 => Self::Uncoded,
            0x7f00_4000 => Self::Raw,
            0x1000_0000 => Self::Unused,
            _ => return None,
        })
    }
}
