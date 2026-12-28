//! Module parameters. linux: audioreach_set_media_format and helpers.
use crate::{
    Error, Result,
    apm::Handle,
    media::{DATA_FORMAT_FIXED_POINT, Format, MEDIA_FMT_ID_PCM, Pcm},
    wire::Writer,
};
/// Module GUIDs.
pub mod id {
    /// Buffered playback endpoint.
    pub const WR_SHARED_MEM_EP: u32 = 0x0700_1000;
    /// Buffered capture endpoint.
    pub const RD_SHARED_MEM_EP: u32 = 0x0700_1001;
    /// Fixed gain.
    pub const GAIN: u32 = 0x0700_1002;
    /// PCM converter.
    pub const PCM_CNV: u32 = 0x0700_1003;
    /// PCM encoder.
    pub const PCM_ENC: u32 = 0x0700_1004;
    /// PCM decoder.
    pub const PCM_DEC: u32 = 0x0700_1005;
    /// Circular playback endpoint.
    pub const SH_MEM_PULL_MODE: u32 = 0x0700_1006;
    /// Circular capture endpoint.
    pub const SH_MEM_PUSH_MODE: u32 = 0x0700_1007;
    /// Encoder chosen at run time.
    pub const PLACEHOLDER_ENCODER: u32 = 0x0700_1008;
    /// Decoder chosen at run time.
    pub const PLACEHOLDER_DECODER: u32 = 0x0700_1009;
    /// I2S output.
    pub const I2S_SINK: u32 = 0x0700_100a;
    /// I2S input.
    pub const I2S_SOURCE: u32 = 0x0700_100b;
    /// Simple accumulator with limiter.
    pub const SAL: u32 = 0x0700_1010;
    /// Media format converter.
    pub const MFC: u32 = 0x0700_1015;
    /// Data logging.
    pub const DATA_LOGGING: u32 = 0x0700_101a;
    /// AAC decoder.
    pub const AAC_DEC: u32 = 0x0700_101f;
    /// Codec DMA output.
    pub const CODEC_DMA_SINK: u32 = 0x0700_1023;
    /// Codec DMA input.
    pub const CODEC_DMA_SOURCE: u32 = 0x0700_1024;
    /// FLAC decoder.
    pub const FLAC_DEC: u32 = 0x0700_102f;
    /// Echo canceller and noise suppressor.
    pub const SMECNS_V2: u32 = 0x0700_1031;
    /// MP3 decoder.
    pub const MP3_DECODE: u32 = 0x0700_103b;
    /// Gapless stream switch.
    pub const GAPLESS: u32 = 0x0700_104d;
    /// DisplayPort output.
    pub const DISPLAY_PORT_SINK: u32 = 0x0700_1069;
    /// Speaker protection.
    pub const SPEAKER_PROTECTION: u32 = 0x0700_10e2;
    /// Speaker voltage and current feedback.
    pub const SPEAKER_PROTECTION_VI: u32 = 0x0700_10e3;
    /// Opus decoder.
    pub const OPUS_DEC: u32 = 0x0700_1174;
    /// Audio interface output.
    pub const AUDIO_IF_SINK: u32 = 0x0700_117c;
    /// Audio interface input.
    pub const AUDIO_IF_SOURCE: u32 = 0x0700_117d;
}
/// Parameter GUIDs.
pub mod key {
    /// Gain.
    pub const GAIN: u32 = 0x0800_1006;
    /// Capture buffer layout.
    pub const RD_SH_MEM_CFG: u32 = 0x0800_1007;
    /// PCM output format.
    pub const PCM_OUTPUT_FORMAT_CFG: u32 = 0x0800_1008;
    /// Pull and push mode buffers.
    pub const SH_MEM_PULL_PUSH_MODE_CFG: u32 = 0x0800_100a;
    /// Module behind a placeholder.
    pub const REAL_MODULE_ID: u32 = 0x0800_100b;
    /// Input media format.
    pub const MEDIA_FORMAT: u32 = 0x0800_100c;
    /// Limiter output width.
    pub const SAL_OUTPUT_CFG: u32 = 0x0800_1016;
    /// Hardware endpoint format.
    pub const HW_EP_MF_CFG: u32 = 0x0800_1017;
    /// Hardware endpoint frame size in milliseconds.
    pub const HW_EP_FRAME_SIZE_FACTOR: u32 = 0x0800_1018;
    /// I2S interface.
    pub const I2S_INTF_CFG: u32 = 0x0800_1019;
    /// Limiter switch.
    pub const SAL_LIMITER_ENABLE: u32 = 0x0800_101e;
    /// Converter output format.
    pub const MFC_OUTPUT_MEDIA_FORMAT: u32 = 0x0800_1024;
    /// Module switch.
    pub const MODULE_ENABLE: u32 = 0x0800_1026;
    /// Data logging.
    pub const DATA_LOGGING_CONFIG: u32 = 0x0800_1031;
    /// Volume.
    pub const VOL_CTRL_MASTER_GAIN: u32 = 0x0800_1035;
    /// Encoder rate.
    pub const ENC_BITRATE: u32 = 0x0800_1052;
    /// Codec DMA interface.
    pub const CODEC_DMA_INTF_CFG: u32 = 0x0800_1063;
    /// Samples to drop at the start.
    pub const REMOVE_INITIAL_SILENCE: u32 = 0x0800_114b;
    /// Early end-of-stream notice.
    pub const EARLY_EOS_DELAY: u32 = 0x0800_114c;
    /// DisplayPort interface.
    pub const DISPLAY_PORT_INTF_CFG: u32 = 0x0800_1154;
    /// Samples to drop at the end.
    pub const REMOVE_TRAILING_SILENCE: u32 = 0x0800_115d;
    /// Hardware endpoint power mode.
    pub const HW_EP_POWER_MODE_CFG: u32 = 0x0800_1176;
    /// Speaker protection mode.
    pub const SP_OP_MODE: u32 = 0x0800_11e9;
    /// Speaker feedback mode.
    pub const SP_VI_OP_MODE_CFG: u32 = 0x0800_11f4;
    /// Speaker feedback extra mode.
    pub const SP_VI_EX_MODE_CFG: u32 = 0x0800_11ff;
    /// Speaker feedback channels.
    pub const SP_VI_CHANNEL_MAP_CFG: u32 = 0x0800_1203;
    /// Alignment of samples in endpoint DMA.
    pub const HW_EP_DMA_DATA_ALIGN: u32 = 0x0800_1233;
    /// Audio interface.
    pub const AUDIO_IF_INTF_CFG: u32 = 0x0800_1b11;
    /// Hardware endpoint frame duration.
    pub const HW_EP_FRAME_DURATION: u32 = 0x0800_1b2f;
}
/// Default volume, unity in Q3.13.
pub const VOL_CTRL_DEFAULT_GAIN: u16 = 0x2000;
/// I2S port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I2s {
    /// Audio interface block.
    pub lpaif: u32,
    /// Interface index, 0 for primary.
    pub index: u32,
    /// Data line, 1 for SD0.
    pub line: u16,
    /// Does the DSP drive the word select?
    pub master: bool,
}
/// Codec DMA port of a macro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CodecDma {
    /// 1 for RX and TX, 2 for WSA, 3 for VA, 4 for AXI.
    pub lpaif: u32,
    /// One more than the DMA index.
    pub index: u32,
    /// Active channels.
    pub mask: u32,
}
/// QAIF port. linux: struct param_id_audio_if_intf_cfg.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AudioIf {
    /// Interface block.
    pub kind: u16,
    /// Interface index.
    pub index: u16,
    /// TDM, PCM or I2S.
    pub mode: u16,
    /// Share data out with other masters.
    pub shared_out: bool,
    /// Active slots.
    pub slots: u32,
    /// Slots in a frame.
    pub slot_count: u16,
    /// Bits in a slot.
    pub slot_width: u16,
    /// Active data lanes.
    pub lanes: u32,
    /// Frame sync rate.
    pub rate: u32,
    /// Frame sync source.
    pub sync_source: u16,
    /// Frame sync shape.
    pub sync_mode: u16,
    /// Invert the frame sync.
    pub invert_sync: bool,
    /// Data delay in bit clocks.
    pub delay: u16,
    /// Bit clock type.
    pub clock: u16,
    /// Invert the internal bit clock.
    pub invert_internal: bool,
    /// Invert the external bit clock.
    pub invert_external: bool,
}
/// Buffers of a pull or push mode endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Circular {
    /// Ring address.
    pub ring: u64,
    /// Ring bytes.
    pub bytes: u32,
    /// Ring mapping.
    pub map: Handle,
    /// Position buffer address.
    pub position: u64,
    /// Position mapping.
    pub position_map: Handle,
}
/// A parameter value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Parameter<'a> {
    /// Input format of a shared memory playback endpoint.
    Media(Format),
    /// Output format of a PCM decoder, encoder or converter. The flag
    /// selects interleaved samples.
    Output(Pcm, bool),
    /// Output format of a media format converter.
    Convert(Pcm),
    /// Endpoint rate, bits, channels and data format.
    Endpoint(u32, u16, u16, u32),
    /// Endpoint frame size factor.
    FrameSize(u32),
    /// Endpoint frame in microseconds, with bounds for normalization.
    FrameDuration(u32, Option<(u32, u32)>),
    /// Endpoint power mode.
    Power(u32),
    /// Endpoint sample alignment, true for the low bits.
    AlignLow(bool),
    /// I2S interface.
    I2s(I2s),
    /// Codec DMA interface.
    CodecDma(CodecDma),
    /// QAIF interface.
    AudioIf(AudioIf),
    /// DisplayPort channel allocation, stream and controller index.
    DisplayPort(u32, u32, u32),
    /// Ring of a pull or push mode endpoint.
    Circular(Circular),
    /// Frames per capture buffer and metadata flags.
    Read(u32, u32),
    /// Module switch.
    Enable(bool),
    /// Volume in Q3.13.
    Volume(u16),
    /// Gain of the gain module.
    Gain(u16),
    /// Limiter output bits.
    LimiterBits(u32),
    /// Limiter switch.
    Limiter(bool),
    /// Encoder bits per second.
    Bitrate(u32),
    /// Module behind a placeholder.
    Real(u32),
    /// Samples to drop at the start.
    TrimStart(u32),
    /// Samples to drop at the end.
    TrimEnd(u32),
    /// Early end-of-stream notice in milliseconds.
    EarlyEnd(u32),
    /// Speaker protection mode, 0 for normal.
    Protection(u32),
    /// Feedback mode with one word per speaker.
    Feedback(u32, &'a [u32]),
    /// Voltage and current channel pairs.
    FeedbackMap(&'a [u32]),
    /// Factory mode of the feedback module.
    FeedbackFactory(u32),
    /// Log code, tap point and mode.
    Logging(u32, u32, u32),
    /// Calibration data from the caller, without its padding.
    Raw(u32, &'a [u8]),
}
impl Parameter<'_> {
    /// Parameter GUID.
    pub const fn key(&self) -> u32 {
        match *self {
            Self::Media(_) => key::MEDIA_FORMAT,
            Self::Output(..) => key::PCM_OUTPUT_FORMAT_CFG,
            Self::Convert(_) => key::MFC_OUTPUT_MEDIA_FORMAT,
            Self::Endpoint(..) => key::HW_EP_MF_CFG,
            Self::FrameSize(_) => key::HW_EP_FRAME_SIZE_FACTOR,
            Self::FrameDuration(..) => key::HW_EP_FRAME_DURATION,
            Self::Power(_) => key::HW_EP_POWER_MODE_CFG,
            Self::AlignLow(_) => key::HW_EP_DMA_DATA_ALIGN,
            Self::I2s(_) => key::I2S_INTF_CFG,
            Self::CodecDma(_) => key::CODEC_DMA_INTF_CFG,
            Self::AudioIf(_) => key::AUDIO_IF_INTF_CFG,
            Self::DisplayPort(..) => key::DISPLAY_PORT_INTF_CFG,
            Self::Circular(_) => key::SH_MEM_PULL_PUSH_MODE_CFG,
            Self::Read(..) => key::RD_SH_MEM_CFG,
            Self::Enable(_) => key::MODULE_ENABLE,
            Self::Volume(_) => key::VOL_CTRL_MASTER_GAIN,
            Self::Gain(_) => key::GAIN,
            Self::LimiterBits(_) => key::SAL_OUTPUT_CFG,
            Self::Limiter(_) => key::SAL_LIMITER_ENABLE,
            Self::Bitrate(_) => key::ENC_BITRATE,
            Self::Real(_) => key::REAL_MODULE_ID,
            Self::TrimStart(_) => key::REMOVE_INITIAL_SILENCE,
            Self::TrimEnd(_) => key::REMOVE_TRAILING_SILENCE,
            Self::EarlyEnd(_) => key::EARLY_EOS_DELAY,
            Self::Protection(_) => key::SP_OP_MODE,
            Self::Feedback(..) => key::SP_VI_OP_MODE_CFG,
            Self::FeedbackMap(_) => key::SP_VI_CHANNEL_MAP_CFG,
            Self::FeedbackFactory(_) => key::SP_VI_EX_MODE_CFG,
            Self::Logging(..) => key::DATA_LOGGING_CONFIG,
            Self::Raw(id, _) => id,
        }
    }
    /// Linux counts padding to eight bytes in the size of the parameters
    /// it groups, and sends the others with their exact size.
    const fn padding(&self) -> usize {
        match self {
            Self::Media(_)
            | Self::Output(..)
            | Self::Endpoint(..)
            | Self::FrameSize(_)
            | Self::FrameDuration(..)
            | Self::Power(_)
            | Self::AlignLow(_)
            | Self::I2s(_)
            | Self::CodecDma(_)
            | Self::AudioIf(_)
            | Self::DisplayPort(..)
            | Self::Read(..)
            | Self::Gain(_)
            | Self::Feedback(..)
            | Self::FeedbackMap(_)
            | Self::FeedbackFactory(_) => 8,
            _ => 4,
        }
    }
    fn body(&self, w: &mut Writer<'_>) -> Result<()> {
        match *self {
            Self::Media(Format::Pcm(pcm)) => {
                w.words(&[DATA_FORMAT_FIXED_POINT, MEDIA_FMT_ID_PCM, 0])?;
                let mark = w.len();
                pcm.body(w)?;
                // The size Linux sends counts the padding and the 16-byte
                // parameter header less the 12-byte format header.
                let body = (12 + w.len() - mark).next_multiple_of(8);
                w.patch(mark - 4, body + 4)
            }
            Self::Media(format) => format.compressed(w),
            Self::Output(pcm, interleaved) => {
                w.words(&[DATA_FORMAT_FIXED_POINT, MEDIA_FMT_ID_PCM, 0])?;
                let mark = w.len();
                pcm.output(w, interleaved)?;
                w.patch(mark - 4, (w.len() - mark).next_multiple_of(4))
            }
            Self::Convert(pcm) => {
                pcm.check()?;
                w.word(pcm.rate)?;
                w.half(pcm.bits)?;
                w.half(pcm.channels.count())?;
                for &p in pcm.channels.positions() {
                    w.half(u16::from(p))?;
                }
                Ok(())
            }
            Self::Endpoint(rate, bits, channels, data) => {
                if rate == 0 || bits == 0 || channels == 0 {
                    return Err(Error::Format);
                }
                w.word(rate)?;
                w.half(bits)?;
                w.half(channels)?;
                w.word(data)
            }
            Self::FrameDuration(us, bounds) => {
                let (low, high) = bounds.unwrap_or((0, 0));
                if us == 0 || (bounds.is_some() && !(low <= us && us <= high)) {
                    return Err(Error::Range);
                }
                w.words(&[us, u32::from(bounds.is_some()), low, high])
            }
            Self::I2s(i) => {
                w.words(&[i.lpaif, i.index])?;
                w.half(i.line)?;
                w.half(u16::from(i.master))
            }
            Self::CodecDma(c) => {
                if c.index == 0 || c.mask == 0 {
                    return Err(Error::Range);
                }
                w.words(&[c.lpaif, c.index, c.mask])
            }
            Self::AudioIf(a) => {
                if a.slots == 0 || a.slot_count == 0 || a.slot_width == 0 || a.lanes == 0 {
                    return Err(Error::Range);
                }
                for v in [a.kind, a.index, a.mode, u16::from(a.shared_out)] {
                    w.half(v)?;
                }
                w.word(a.slots)?;
                w.half(a.slot_count)?;
                w.half(a.slot_width)?;
                w.words(&[a.lanes, a.rate])?;
                for v in [
                    a.sync_source,
                    a.sync_mode,
                    u16::from(a.invert_sync),
                    a.delay,
                    a.clock,
                ] {
                    w.half(v)?;
                }
                w.bytes(&[a.invert_internal.into(), a.invert_external.into()])
            }
            Self::DisplayPort(allocation, stream, index) => w.words(&[allocation, stream, index]),
            Self::Circular(c) => {
                if c.bytes == 0 {
                    return Err(Error::Range);
                }
                w.address(c.ring)?;
                w.words(&[c.bytes, c.map.get()])?;
                w.address(c.position)?;
                w.word(c.position_map.get())
            }
            Self::Read(frames, flags) => w.words(&[frames, flags]),
            Self::Enable(on) | Self::Limiter(on) | Self::AlignLow(on) => w.word(u32::from(on)),
            Self::Volume(v) | Self::Gain(v) => w.word(u32::from(v)),
            Self::FrameSize(v)
            | Self::Power(v)
            | Self::LimiterBits(v)
            | Self::Bitrate(v)
            | Self::Real(v)
            | Self::TrimStart(v)
            | Self::TrimEnd(v)
            | Self::EarlyEnd(v)
            | Self::Protection(v)
            | Self::FeedbackFactory(v) => w.word(v),
            Self::Feedback(mode, speakers) => {
                if speakers.is_empty() {
                    return Err(Error::Range);
                }
                w.count(speakers.len())?;
                w.words(&[mode, 0])?;
                w.words(speakers)
            }
            Self::FeedbackMap(channels) => {
                if channels.is_empty() || channels.len() % 2 != 0 {
                    return Err(Error::Range);
                }
                w.count(channels.len())?;
                w.words(channels)
            }
            Self::Logging(code, tap, mode) => w.words(&[code, tap, mode]),
            Self::Raw(id, bytes) => {
                if id == 0 || bytes.is_empty() {
                    return Err(Error::Range);
                }
                w.bytes(bytes)
            }
        }
    }
}
/// One parameter of one module instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setting<'a> {
    /// Module instance.
    pub instance: u32,
    /// Value.
    pub value: Parameter<'a>,
}
impl<'a> Setting<'a> {
    /// Construct a setting.
    pub const fn new(instance: u32, value: Parameter<'a>) -> Self {
        Self { instance, value }
    }
    /// Write the header and value on an 8-byte boundary.
    pub(crate) fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        if self.instance == 0 {
            return Err(Error::Identifier);
        }
        w.align(8)?;
        let p = w.begin(self.instance, self.value.key())?;
        self.value.body(w)?;
        w.end(p, self.value.padding())
    }
}
