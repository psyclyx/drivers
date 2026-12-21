//! Encoder configuration, packetizer and link adaptation controls.
//! linux: q6afe_send_enc_config.
use super::{
    ADAPTIVE, Adaptive, BLOCK, CELT, COMMUNICATION, COP, COP_V2, Celt, Config, Custom, Direction,
    ENCODE, ENCODER, Error, Feedback, FrameControl, HD, Id, LC3, LDAC, Ldac, Load, MATCH, MEDIA,
    Media, Module, Program, Result, SBC, SPEECH, STREAM_INFO, Sbc, Speech, Value, Writer, lc3,
};
use crate::asm::codec::{AAC, APTX, Aac};

/// Encoder settings. For custom formats, choose the media header for
/// the actual DSP and supply the negotiated codec-specific parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoder<'a> {
    /// SBC.
    Sbc(Sbc),
    /// AAC profile, bitrate and ordered frame controls.
    Aac(Aac, u32, [FrameControl; 2]),
    /// Classic aptX, synchronization mode and channel mode (both 0 through 2).
    Aptx(Custom, u32, u32),
    /// aptX HD.
    Hd(Custom),
    /// CELT.
    Celt(Custom, Celt),
    /// LDAC.
    Ldac(Custom, Ldac<'a>),
    /// Adaptive aptX.
    Adaptive(Custom, &'a Adaptive<'a>),
    /// Adaptive speech.
    Speech(Custom, Speech, Feedback),
    /// LC3.
    Lc3(&'a lc3::Encoder<'a>, Feedback),
}
impl Encoder<'_> {
    /// Media ID for the encoder module.
    pub const fn format(&self) -> u32 {
        match self {
            Self::Sbc(_) => SBC,
            Self::Aac(..) => AAC,
            Self::Aptx(..) => APTX,
            Self::Hd(_) => HD,
            Self::Celt(..) => CELT,
            Self::Ldac(..) => LDAC,
            Self::Adaptive(..) => ADAPTIVE,
            Self::Speech(..) => SPEECH,
            Self::Lc3(..) => LC3,
        }
    }
    fn extent(&self) -> u32 {
        // sizeof(union afe_enc_config_data) is 200 with LC3 support.
        // Subtractions use that union size, not the active variant.
        match self {
            Self::Ldac(..) => 200 - 61,
            Self::Aac(..) => 200 - 8,
            Self::Speech(..) => 20,
            _ => 200,
        }
    }
    fn rate(&self, link: u32) -> u32 {
        match self {
            Self::Ldac(c, _) | Self::Adaptive(c, _) | Self::Speech(c, ..) => c.rate,
            Self::Lc3(c, _) => c.air.rate,
            _ => link,
        }
    }
    pub(super) fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        let bytes = self.extent();
        w.u32(bytes)?;
        let start = w.len();
        match self {
            Self::Sbc(c) => c.write(w)?,
            Self::Aac(a, bitrate, controls) => {
                if !matches!(a.framing, 0 | 3) || (a.object == 29 && a.channels == 1) {
                    return Err(Error::Format);
                }
                a.encoder(w, *bitrate)?;
                for ctrl in controls {
                    w.u32(ctrl.kind)?;
                    w.u32(ctrl.value)?;
                }
            }
            Self::Aptx(c, sync, _) => {
                c.write(w)?;
                w.u32(*sync)?;
            }
            Self::Hd(c) | Self::Speech(c, ..) => c.write(w)?,
            Self::Celt(c, t) => {
                c.write(w)?;
                t.write(w)?;
            }
            Self::Ldac(c, t) => {
                c.write(w)?;
                t.write(w)?;
            }
            Self::Adaptive(c, a) => {
                c.write(w)?;
                a.write(w)?;
                a.abr.write(w)?;
            }
            Self::Lc3(..) => return Err(Error::Format),
        }
        w.zero(
            (bytes as usize)
                .checked_sub(w.len() - start)
                .ok_or(Error::Length)?,
        )
    }
}
const PACKETIZER: Id = Id::new(ENCODER, 0x0001_322e);
const SYNC: Id = Id::new(ENCODER, 0x0001_3205);
const FRAME: Id = Id::new(ENCODER, 0x0001_32ea);
const MONO: Id = Id::new(ENCODER, 0x0001_332a);
const SCRAMBLE: Id = Id::new(ENCODER, 0x0001_323c);
const TABLE: Id = Id::new(ENCODER, 0x0001_32e1);
const COMM: Id = Id::new(ENCODER, COMMUNICATION);
impl<'a> Program<'a> {
    /// SlimBus output. Supply the PCM data presented to the encoder and
    /// the interface timing independently. Linux uses the transport rate
    /// for SBC, AAC, classic aptX, aptX HD and CELT.
    pub fn encoder(
        link: Config<'a>,
        pcm: Media,
        enc: &'a Encoder<'a>,
        scramble: bool,
    ) -> Result<Self> {
        if pcm.rate != enc.rate(link.media.rate) {
            return Err(Error::Format);
        }
        if let Encoder::Aptx(_, sync, mono) = enc
            && (*sync > 2 || *mono > 2)
        {
            return Err(Error::Field);
        }
        let cop = if matches!(enc, Encoder::Lc3(..)) {
            COP_V2
        } else {
            COP
        };
        let modules = Load(Module::Packetizer(cop), Some(Module::Encoder(enc.format())));
        let mut p = Self::new(link, pcm, modules, Direction::Playback)?;
        p.push(ENCODE, Value::Word(enc.format()))?;
        if !matches!(enc, Encoder::Lc3(..)) {
            p.push(BLOCK, Value::Encoder(enc))?;
        }
        match enc {
            Encoder::Aac(_, _, controls) => {
                for ctrl in controls {
                    if ctrl.value != 0 {
                        p.push(FRAME, Value::Pair(ctrl.kind, ctrl.value))?;
                    }
                }
            }
            Encoder::Aptx(_, sync, _) => p.push(SYNC, Value::Word(*sync))?,
            Encoder::Adaptive(_, v) => p.push(Id::new(ENCODER, 0x0001_3324), Value::Adaptive(v))?,
            Encoder::Speech(_, s, _) => p.push(
                Id::new(ENCODER, 0x0001_332b),
                Value::Pair(s.mode, s.swapping),
            )?,
            _ => {}
        }
        p.push(PACKETIZER, Value::Word(cop))?;
        if let Encoder::Lc3(v, _) = enc {
            p.push(Id::new(ENCODER, 0x0001_3381), Value::ToAir(v))?;
            p.push(Id::new(ENCODER, STREAM_INFO), Value::Streams(v.streams))?;
        }
        let paired = matches!(enc, Encoder::Speech(..) | Encoder::Lc3(..));
        if !paired {
            p.push(SCRAMBLE, Value::Word(u32::from(scramble)))?;
        } else if scramble {
            return Err(Error::Field);
        }
        p.adaptation(enc)?;
        p.push(MEDIA, Value::Media(pcm))?;
        if paired {
            p.push(MATCH, Value::Pair(1, 1))?;
        }
        Ok(p)
    }
    fn adaptation(&mut self, enc: &Encoder<'a>) -> Result<()> {
        let abr = match enc {
            Encoder::Aptx(_, _, mono) => {
                self.push(MONO, Value::Word(*mono))?;
                self.mono = Some(MONO);
                None
            }
            Encoder::Ldac(_, v) => v.abr,
            Encoder::Adaptive(_, v) => {
                self.mono = Some(Id::new(ENCODER, 0x0001_3354));
                Some(v.abr)
            }
            Encoder::Lc3(_, f) | Encoder::Speech(_, _, f) => {
                if matches!(enc, Encoder::Lc3(..)) {
                    self.mono = Some(Id::new(ENCODER, 0x0001_3384));
                }
                self.push(COMM, Value::Feedback(*f))?;
                None
            }
            _ => None,
        };
        if let Some(table) = abr {
            self.push(TABLE, Value::Table(table))?;
            self.push(COMM, Value::Feedback(table.feedback))?;
        }
        Ok(())
    }
}
