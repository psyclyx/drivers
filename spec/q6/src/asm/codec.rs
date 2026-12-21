//! Compressed media blocks. linux: q6asm_media_format_block_*,
//! q6asm_enc_cfg_blk_* and q6asm_stream_media_format_block_*.
use super::{ASM_STREAM_CMD_SET_ENCDEC_PARAM, Stream};
use crate::{
    Command, Direction, Encoded, Error, Reply, Result,
    pcm::Channels,
    wire::{Writer, length32},
};
/// AAC format shared by the encoder and decoder.
pub const AAC: u32 = 0x0001_0da6;
/// Classic aptX decoder.
pub const APTX: u32 = 0x0001_31ff;
/// Decoder Bluetooth address parameter.
pub const APTX_DECODER_BT_ADDRESS: u32 = 0x0001_3201;
/// MPEG Layer II.
pub const MP2: u32 = 0x0001_0de9;
/// IEC 61937 passthrough format selected at compressed open.
pub const IEC: u32 = 0;
/// AMR narrowband frames.
pub const AMR_NB: u32 = 0x0001_0beb;
/// AMR wideband frames.
pub const AMR_WB: u32 = 0x0001_0bec;
/// MPEG-1 Layer III.
pub const MP3: u32 = 0x0001_0be9;
/// AC-3.
pub const AC3: u32 = 0x0001_0dee;
/// Enhanced AC-3.
pub const EAC3: u32 = 0x0001_0def;
/// DTS.
pub const DTS: u32 = 0x0001_0d88;
/// TrueHD.
pub const TRUEHD: u32 = 0x0001_3215;
/// MAT.
pub const MAT: u32 = 0x0001_0d8a;
/// Set IEC 60958 transport format.
pub const ASM_DATA_CMD_IEC_60958_MEDIA_FMT: u32 = 0x0001_321e;
/// Set IEC 60958 frame rate.
pub const ASM_DATA_CMD_IEC_60958_FRAME_RATE: u32 = 0x0001_0d87;
/// AAC media format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aac {
    /// ADTS, LOAS, ADIF, raw or LATM, 0 through 4. LATM is decode-only.
    pub framing: u16,
    /// AAC audio object type.
    pub object: u16,
    /// MPEG channel configuration.
    pub channels: u16,
    /// Sample rate.
    pub rate: u32,
}

fn program_extent(bits: u16) -> (usize, u16) {
    (usize::from(bits).div_ceil(8), bits.wrapping_neg() & 7)
}
impl Aac {
    pub(crate) fn decoder(self, w: &mut Writer<'_>, pce_bits: u16) -> Result<()> {
        if self.framing > 4 || !matches!(self.object, 2 | 5 | 22 | 29) {
            return Err(Error::Format);
        }
        w.u16(self.framing)?;
        w.u16(self.object)?;
        w.u16(self.channels)?;
        w.u16(pce_bits)?;
        w.u32(self.rate)
    }
    pub(crate) fn encoder(self, w: &mut Writer<'_>, bitrate: u32) -> Result<()> {
        // linux: aac_in.c AUDIO_SET_AAC_ENC_CONFIG accepts ADTS, LOAS,
        // ADIF and raw. Native channel mode is zero. BSAC is decode-only.
        if self.framing > 3 || !matches!(self.object, 2 | 5 | 29) || self.channels > 2 {
            return Err(Error::Format);
        }
        w.u32(bitrate)?;
        w.u32(u32::from(self.object))?;
        w.u16(self.framing)?;
        w.u16(self.channels)?;
        w.u32(self.rate)
    }

    pub(super) fn program(
        self,
        dir: Direction,
        bits: u16,
        element: &[u8],
        w: &mut Writer<'_>,
    ) -> Result<()> {
        if dir != Direction::Playback || self.framing != 3 || self.channels != 0 || bits == 0 {
            return Err(Error::Format);
        }
        let (len, padding) = program_extent(bits);
        if element.len() != len {
            return Err(Error::Field);
        }
        self.decoder(w, bits)?;
        let dst = w.block(element.len())?;
        dst.copy_from_slice(element);
        if let Some(tail) = dst.last_mut() {
            *tail &= u8::MAX << padding;
        }
        w.pad()
    }
}

/// FLAC STREAMINFO and frame lengths.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flac {
    /// Stream contains STREAMINFO.
    pub present: bool,
    /// Channels.
    pub channels: u16,
    /// Minimum and maximum block size.
    pub block: [u16; 2],
    /// Original audio MD5, zero for unknown.
    pub md5: [u8; 16],
    /// Sample rate.
    pub rate: u32,
    /// Minimum and maximum frame size. Either zero denotes unknown.
    pub frame: [u32; 2],
    /// Bits per sample.
    pub bits: u16,
}

/// Apple Lossless configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alac {
    /// Samples per frame.
    pub frame: u32,
    /// Compatible version.
    pub version: u8,
    /// Bit depth.
    pub bits: u8,
    /// Rice coding parameters pb, mb and kb.
    pub rice: [u8; 3],
    /// Channels.
    pub channels: u8,
    /// Maximum run length.
    pub run: u16,
    /// Maximum bytes per frame.
    pub max_bytes: u32,
    /// Average bit rate.
    pub bitrate: u32,
    /// Sample rate.
    pub rate: u32,
    /// Channel layout tag.
    pub layout: u32,
}

/// Monkey's Audio configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ape {
    /// Compatible version.
    pub version: u16,
    /// Compression level.
    pub compression: u16,
    /// Format flags.
    pub flags: u32,
    /// Blocks per frame.
    pub blocks: u32,
    /// Blocks in the final frame.
    pub last: u32,
    /// Total frames.
    pub frames: u32,
    /// Sample bits.
    pub bits: u16,
    /// Channels.
    pub channels: u16,
    /// Sample rate.
    pub rate: u32,
    /// Seek table present.
    pub seek: bool,
}

/// WMA v9 or v10 Pro configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wma {
    /// Format tag.
    pub tag: u16,
    /// Channels.
    pub channels: u16,
    /// Sample rate.
    pub rate: u32,
    /// Average bytes per second.
    pub bytes: u32,
    /// Block alignment.
    pub align: u16,
    /// Bits per sample.
    pub bits: u16,
    /// Speaker mask.
    pub mask: u32,
    /// Encoder options.
    pub options: u16,
    /// Two extended option fields for Pro.
    pub pro: Option<(u16, u32)>,
}

/// Encoder or decoder configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Codec {
    /// AAC v2 playback.
    Aac(Aac),
    /// AAC v2 capture and bitrate.
    AacEncoder(Aac, u32),
    /// FLAC.
    Flac(Flac),
    /// Apple Lossless.
    Alac(Alac),
    /// Monkey's Audio.
    Ape(Ape),
    /// Windows Media Audio.
    Wma(Wma),
    /// Vorbis packet framing.
    Vorbis(u32),
    /// Wideband flag, encoder mode and DTX mode.
    Amr(bool, u16, u16),
    /// AMR-WB+ frame format.
    AmrWbPlus(u32),
    /// G.711 A-law flag and sample rate.
    G711(bool, u32),
    /// aptX sample rate.
    Aptx(u32),
    /// DSD version, MSB-first, block size, channels and data rate.
    Dsd(u16, bool, u16, u16, u32),
    /// Generic compressed format with sample bits and rate.
    Generic(Channels, u16, u32),
}

impl Codec {
    /// Media ID to send when opening the stream.
    pub const fn id(self) -> u32 {
        match self {
            Self::Aac(_) | Self::AacEncoder(..) => AAC,
            Self::Flac(_) => 0x0001_0c16,
            Self::Alac(_) => 0x0001_2f31,
            Self::Ape(_) => 0x0001_2f32,
            Self::Wma(w) if w.pro.is_some() => 0x0001_0da7,
            Self::Wma(_) => 0x0001_0da8,
            Self::Vorbis(_) => 0x0001_0c15,
            Self::Amr(true, ..) => AMR_WB,
            Self::Amr(false, ..) => AMR_NB,
            Self::AmrWbPlus(_) => 0x0001_0da9,
            Self::G711(true, _) => 0x0001_0bf7,
            Self::G711(false, _) => 0x0001_0c2e,
            Self::Aptx(_) => APTX,
            Self::Dsd(..) => 0x0001_2f3e,
            Self::Generic(..) => 0x0001_3212,
        }
    }
    pub(super) fn write(self, dir: Direction, w: &mut Writer<'_>) -> Result<()> {
        match (self, dir) {
            (Self::AacEncoder(..) | Self::Amr(..), Direction::Capture) | (Self::G711(..), _) => {}
            (Self::AacEncoder(..) | Self::Amr(..), _) | (_, Direction::Capture) => {
                return Err(Error::Format);
            }
            _ => {}
        }
        match self {
            Self::Aac(a) => a.decoder(w, 0),
            Self::AacEncoder(a, bitrate) => a.encoder(w, bitrate),
            Self::Flac(f) => {
                if f.block[0] > f.block[1] || (f.frame[1] != 0 && f.frame[0] > f.frame[1]) {
                    return Err(Error::Field);
                }
                w.u16(u16::from(f.present))?;
                w.u16(f.channels)?;
                w.u16(f.block[0])?;
                w.u16(f.block[1])?;
                w.bytes(&f.md5)?;
                w.u32(f.rate)?;
                w.u32(f.frame[0])?;
                w.u32(f.frame[1])?;
                w.u16(f.bits)?;
                w.u16(0)
            }
            Self::Alac(a) => {
                w.u32(a.frame)?;
                w.bytes(&[a.version, a.bits])?;
                w.bytes(&a.rice)?;
                w.bytes(&[a.channels])?;
                w.u16(a.run)?;
                w.u32(a.max_bytes)?;
                w.u32(a.bitrate)?;
                w.u32(a.rate)?;
                w.u32(a.layout)
            }
            Self::Ape(a) => {
                w.u16(a.version)?;
                w.u16(a.compression)?;
                w.u32(a.flags)?;
                w.u32(a.blocks)?;
                w.u32(a.last)?;
                w.u32(a.frames)?;
                w.u16(a.bits)?;
                w.u16(a.channels)?;
                w.u32(a.rate)?;
                w.u32(u32::from(a.seek))
            }
            Self::Wma(a) => {
                w.u16(a.tag)?;
                w.u16(a.channels)?;
                w.u32(a.rate)?;
                w.u32(a.bytes)?;
                w.u16(a.align)?;
                w.u16(a.bits)?;
                w.u32(a.mask)?;
                w.u16(a.options)?;
                if let Some((opt, extra)) = a.pro {
                    w.u16(opt)?;
                    w.u32(extra)
                } else {
                    w.u16(0)
                }
            }
            Self::Vorbis(n) | Self::G711(_, n) | Self::AmrWbPlus(n) | Self::Aptx(n) => w.u32(n),
            Self::Amr(wide, mode, dtx) => {
                if mode > 7 + u16::from(wide) || dtx > 3 {
                    return Err(Error::Format);
                }
                w.u16(mode)?;
                w.u16(dtx)
            }
            Self::Dsd(version, msb, block, channels, hz) => {
                if !(1..=8).contains(&channels) {
                    return Err(Error::Channel);
                }
                w.u16(version)?;
                w.u16(u16::from(msb))?;
                w.u16(block)?;
                w.u16(channels)?;
                w.zero(8)?;
                w.u32(hz)
            }
            Self::Generic(channels, bits, rate) => {
                channels.write(w, 8)?;
                w.u16(u16::from(channels.count()))?;
                w.u16(bits)?;
                w.u32(rate)
            }
        }
    }
}
/// Direct codec operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control<'a> {
    /// IEC 60958 rate and channel count.
    Iec(u32, u32),
    /// IEC 60958 frame rate.
    FrameRate(u32),
    /// Encoder bitrate.
    Bitrate(u32),
    /// AAC left and right single-channel elements.
    DualMono(u16, u16),
    /// AAC stereo downmix coefficient selection.
    StereoMix(u32),
    /// Classic aptX decoder Bluetooth address in HCI wire order,
    /// least significant byte first (LAP, UAP and NAP).
    AptxAddress([u8; 6]),
    /// Encoder or decoder parameter ID and data.
    Parameter(u32, &'a [u8]),
    /// Service, parameter ID and data for the v2 command.
    Service(u16, u32, &'a [u8]),
}

/// Apply one encoder or decoder control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Configure<'a> {
    /// Session and stream.
    pub stream: Stream,
    /// Parameter to set.
    pub control: Control<'a>,
}

fn address_words(addr: [u8; 6]) -> [u32; 3] {
    [
        u32::from_le_bytes([addr[0], addr[1], addr[2], 0]),
        u32::from(addr[3]),
        u32::from(u16::from_le_bytes([addr[4], addr[5]])),
    ]
}
impl Command for Configure<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let mut opcode = ASM_STREAM_CMD_SET_ENCDEC_PARAM;
        match self.control {
            Control::Iec(rate, channels) => {
                opcode = ASM_DATA_CMD_IEC_60958_MEDIA_FMT;
                w.u32(rate)?;
                w.u32(channels)?;
            }
            Control::FrameRate(rate) => {
                opcode = ASM_DATA_CMD_IEC_60958_FRAME_RATE;
                w.u32(rate)?;
            }
            Control::AptxAddress(addr) => {
                w.u32(APTX_DECODER_BT_ADDRESS)?;
                w.u32(12)?;
                for word in address_words(addr) {
                    w.u32(word)?;
                }
            }
            Control::DualMono(left, right) => {
                w.u32(0x0001_0c64)?;
                w.u32(4)?;
                w.u16(left)?;
                w.u16(right)?;
            }
            Control::Bitrate(n) | Control::StereoMix(n) => {
                w.u32(if matches!(self.control, Control::Bitrate(_)) {
                    0x0001_0c13
                } else {
                    0x0001_0dd8
                })?;
                w.u32(4)?;
                w.u32(n)?;
            }
            Control::Parameter(id, data) | Control::Service(_, id, data) => {
                if let Control::Service(service, ..) = self.control {
                    opcode = 0x0001_3218;
                    w.u16(service)?;
                    w.u16(0)?;
                }
                w.u32(id)?;
                w.u32(length32(data.len())?)?;
                w.bytes(data)?;
            }
        }
        Ok(self.stream.command(opcode, Reply::Basic, &w))
    }
}

#[cfg(kani)]
#[kani::proof]
fn aptx_address_is_lossless() {
    let address: [u8; 6] = kani::any();
    let [lap, uap, nap] = address_words(address);
    assert!(lap < 1 << 24 && uap < 1 << 8 && nap < 1 << 16);
    let [a, b, c, _] = lap.to_le_bytes();
    let [d, _, _, _] = uap.to_le_bytes();
    let [e, f, _, _] = nap.to_le_bytes();
    assert!(address == [a, b, c, d, e, f]);
}

#[cfg(kani)]
#[kani::proof]
fn program_config_alignment() {
    let bits: u16 = kani::any();
    let (bytes, padding) = program_extent(bits);
    let tail = usize::from(padding);
    assert!(bytes * 8 == usize::from(bits) + tail);
    assert!(bytes.next_multiple_of(4) == usize::from(bits).div_ceil(32) * 4);
    assert!(bytes <= 8192);
}
