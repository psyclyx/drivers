//! Depacketizer, presentation timing and decoder setup.
//! linux: q6afe_send_dec_config and q6afe_send_ttp_config.
use super::{
    ADAPTIVE, COMMUNICATION, Config, DECODE, DECODER, Direction, Error, Feedback, Id, LC3, Load,
    MATCH, MEDIA, Media, Module, Program, Result, SBC, SPEECH, STREAM_INFO, Speech, UNPACK,
    UNPACK_V1, UNPACK_V2, Value, Writer, lc3,
};
use crate::asm::codec::{AAC, Aac};
/// Input stream or feedback profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decoder<'a> {
    /// SBC with maximum buffer count and initial prefill in milliseconds.
    Sbc(u16, u16),
    /// AAC format, maximum buffer count and initial prefill.
    Aac(Aac, u16, u16),
    /// Adaptive decoder. Pass true for 44.1 kHz, false for 48 kHz.
    Adaptive(bool),
    /// Link-quality feedback for an adaptive output encoder.
    AdaptiveFeedback(Feedback),
    /// LDAC feedback without a decoder.
    LdacFeedback(Feedback),
    /// Adaptive speech mode and feedback.
    Speech(Speech, Feedback),
    /// Low energy codec and feedback.
    Lc3(&'a lc3::Decoder<'a>, Feedback),
}
impl Decoder<'_> {
    fn modules(&self) -> Load {
        let (cop, format) = match self {
            Self::Sbc(..) => (UNPACK_V1, Some(SBC)),
            Self::Aac(..) => (UNPACK_V1, Some(AAC)),
            Self::Speech(..) => (UNPACK_V1, Some(SPEECH)),
            Self::LdacFeedback(_) => (UNPACK, None),
            Self::Adaptive(..) | Self::AdaptiveFeedback(_) => (UNPACK_V1, None),
            Self::Lc3(..) => (UNPACK_V2, None),
        };
        Load(Module::Depacketizer(cop), format.map(Module::Decoder))
    }
    fn rate(&self, link: u32, pcm: u32) -> u32 {
        match self {
            Self::Sbc(..) => pcm,
            Self::Aac(a, ..) => a.rate,
            Self::Adaptive(true) => 44_100,
            Self::Adaptive(false) | Self::Lc3(..) => 48_000,
            Self::Speech(..) | Self::AdaptiveFeedback(_) => 32_000,
            Self::LdacFeedback(_) => link,
        }
    }
    pub(super) fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        // sizeof(union afe_dec_config_data), with the packed LC3 stream maps.
        let at = w.len();
        match self {
            Self::Aac(a, ..) => {
                if !matches!(a.channels, 0..=2 | 6) {
                    return Err(Error::Format);
                }
                a.decoder(w, 0)?;
            }
            Self::Adaptive(low) => w.u32(u32::from(*low))?,
            _ => return Err(Error::Format),
        }
        w.zero(137 - (w.len() - at))
    }
}
/// Time-to-play controls for the depacketizer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Presentation<'a> {
    /// Enable timestamp generation.
    pub enabled: bool,
    /// Default offset.
    pub default_offset: u32,
    /// Settling time. Drop mode measures it in microseconds.
    pub time: u32,
    /// True for settle, false for drop.
    pub settle: bool,
    /// Up to four SSRC and offset pairs.
    pub offsets: &'a [(u32, u32)],
}
impl Presentation<'_> {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.offsets.len() > 4 {
            return Err(Error::Length);
        }
        w.u32(self.default_offset)?;
        w.u32(self.time)?;
        w.u16(u16::from(self.settle))?;
        w.u16(self.offsets.len() as u16)?;
        for &(ssrc, offset) in self.offsets {
            w.u32(ssrc)?;
            w.u32(offset)?;
        }
        w.zero((4 - self.offsets.len()) * 8)
    }
}
const UNPACKER: Id = Id::new(DECODER, 0x0001_3235);
const CONFIG: Id = Id::new(DECODER, 0x0001_3232);
const BUFFER: Id = Id::new(DECODER, 0x0001_32ec);
impl<'a> Program<'a> {
    /// SlimBus input. A feedback-only path loads just a depacketizer.
    pub fn decoder(
        link: Config<'a>,
        pcm: Media,
        dec: &'a Decoder<'a>,
        ttp: Option<Presentation<'a>>,
    ) -> Result<Self> {
        if pcm.rate != dec.rate(link.media.rate, pcm.rate) {
            return Err(Error::Format);
        }
        let modules = dec.modules();
        let Module::Depacketizer(cop) = modules.0 else {
            return Err(Error::Field);
        };
        let mut p = Self::new(link, pcm, modules, Direction::Capture)?;
        p.push(UNPACKER, Value::Word(cop))?;
        match *dec {
            Decoder::Sbc(cap, pre) | Decoder::Aac(_, cap, pre) => {
                if pre > cap || cap > 256 {
                    return Err(Error::Field);
                }
                p.buffer(cap, pre)?;
            }
            Decoder::Adaptive(_) => p.buffer(226, 226)?,
            Decoder::LdacFeedback(f)
            | Decoder::AdaptiveFeedback(f)
            | Decoder::Speech(_, f)
            | Decoder::Lc3(_, f) => {
                p.push(Id::new(DECODER, COMMUNICATION), Value::Feedback(f))?;
            }
        }
        p.push(MEDIA, Value::Media(pcm))?;
        match *dec {
            Decoder::Sbc(..) => p.push(DECODE, Value::Word(SBC))?,
            Decoder::Aac(..) | Decoder::Adaptive(_) => {
                let format = if matches!(dec, Decoder::Aac(..)) {
                    AAC
                } else {
                    ADAPTIVE
                };
                p.push(DECODE, Value::Word(format))?;
                p.push(CONFIG, Value::Decode(dec))?;
            }
            Decoder::Speech(s, _) => {
                p.push(MATCH, Value::Pair(1, 1))?;
                p.push(DECODE, Value::Word(SPEECH))?;
                p.push(
                    Id::new(DECODER, 0x0001_334d),
                    Value::Pair(s.mode, s.swapping),
                )?;
            }
            Decoder::Lc3(c, f) => p.receive_lc3(c, f.enabled)?,
            Decoder::LdacFeedback(_) | Decoder::AdaptiveFeedback(_) => {}
        }
        if let Some(v) = ttp {
            p.push(
                Id::new(DECODER, 0x0001_32ef),
                Value::Word(u32::from(v.enabled)),
            )?;
            p.push(Id::new(DECODER, 0x0001_32f0), Value::Presentation(v))?;
        }
        Ok(p)
    }
    fn buffer(&mut self, cap: u16, pre: u16) -> Result<()> {
        self.push(
            BUFFER,
            Value::Pair(0, u32::from(cap) | (u32::from(pre) << 16)),
        )
    }
    fn receive_lc3(&mut self, c: &'a lc3::Decoder<'a>, feedback: bool) -> Result<()> {
        self.push(MATCH, Value::Pair(1, 1))?;
        let streams = Id::new(DECODER, STREAM_INFO);
        if !c.locations.is_empty() {
            self.push(DECODE, Value::Word(LC3))?;
            self.push(Id::new(DECODER, 0x0001_3391), Value::FromAir(c))?;
            self.push(streams, Value::Streams(c.receive))?;
        } else if !c.receive.is_empty() {
            return Err(Error::Field);
        }
        self.push(streams, Value::Streams(c.transmit))?;
        if !feedback {
            self.push(DECODE, Value::Word(LC3))?;
        }
        Ok(())
    }
}
