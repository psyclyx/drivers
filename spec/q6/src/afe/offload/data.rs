//! Packed fields in the AFE codec variant union.
use super::{Error, Feedback, Result, Writer};
use crate::pcm::Channels;

/// Subband codec settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sbc {
    /// Four or eight subbands.
    pub subbands: u32,
    /// Encoded block length in samples.
    pub blocks: u32,
    /// Native, mono, stereo, dual mono or joint stereo (0, 1, 2, 8, 9).
    pub mode: u32,
    /// SNR allocation when set, loudness otherwise.
    pub snr: bool,
    /// Bits per second.
    pub bitrate: u32,
    /// Output sample rate in Hz or zero for native.
    pub rate: u32,
}
impl Sbc {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if !matches!(self.subbands, 4 | 8)
            || !matches!(self.blocks, 4 | 8 | 12 | 16)
            || !matches!(self.mode, 0..=2 | 8 | 9)
            || self.bitrate > if self.mode == 1 { 320_000 } else { 512_000 }
            || !matches!(self.rate, 0 | 16000 | 32000 | 44100 | 48000)
        {
            return Err(Error::Field);
        }
        for v in [
            self.subbands,
            self.blocks,
            self.mode,
            u32::from(self.snr),
            self.bitrate,
            self.rate,
        ] {
            w.u32(v)?;
        }
        Ok(())
    }
}
/// One AAC frame size or bitrate setting. The two nonzero entries
/// are applied in order, including repeated parameter IDs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FrameControl {
    /// Negotiated control type.
    pub kind: u32,
    /// Zero skips this update.
    pub value: u32,
}

/// Input media information in a custom encoder block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Custom {
    /// Sampling rate in Hz.
    pub rate: u32,
    /// Active channels in the DSP's input order.
    pub channels: Channels,
    /// Codec-provided custom payload size, separate from the outer
    /// union extent selected by this version of the firmware interface.
    pub size: u32,
}
impl Custom {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.size > 180 {
            return Err(Error::Length);
        }
        w.u32(self.rate)?;
        w.u16(u16::from(self.channels.count()))?;
        w.u16(0)?;
        self.channels.write(w, 8)?;
        w.u32(self.size)
    }
}

/// CELT-specific fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Celt {
    /// Encoded bitrate in bits per second.
    pub bitrate: u32,
    /// Frame length in samples.
    pub samples: u16,
    /// Complexity level through ten.
    pub complexity: u16,
    /// Independent, short-term or long-term prediction.
    pub prediction: u16,
    /// Variable bitrate.
    pub vbr: bool,
}
impl Celt {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if !(32_000..=1_536_000).contains(&self.bitrate)
            || !matches!(self.samples, 64 | 128 | 256 | 512)
            || self.complexity > 10
            || self.prediction > 2
        {
            return Err(Error::Field);
        }
        w.u32(self.bitrate)?;
        w.u16(self.samples)?;
        w.u16(self.complexity)?;
        w.u16(self.prediction)?;
        w.u16(u16::from(self.vbr))
    }
}
/// Link-quality adaptation table, keyed by the communication instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Abr<'a> {
    /// Up to five pairs of link quality level and bitrate.
    pub levels: &'a [(u32, u32)],
    /// Associated link quality feedback channel.
    pub feedback: Feedback,
}
impl Abr<'_> {
    pub(super) fn table(self, w: &mut Writer<'_>) -> Result<()> {
        if self.levels.len() > 5 {
            return Err(Error::Length);
        }
        w.u32(self.levels.len() as u32)?;
        for (i, &(key, value)) in self.levels.iter().enumerate() {
            if self.levels[..i].iter().any(|&(k, _)| k == key) {
                return Err(Error::Field);
            }
            w.u32(key)?;
            w.u32(value)?;
        }
        w.zero((5 - self.levels.len()) * 8)
    }
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        self.table(w)?;
        self.feedback.write(w, true)?;
        w.bytes(&[1])
    }
}
/// LDAC payload after the custom media header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ldac<'a> {
    /// Target rate, from 303000 to 990000 bits per second.
    pub bitrate: u32,
    /// Native, stereo, dual channel or mono (0, 1, 2, 4).
    pub mode: u16,
    /// Transport payload limit in bytes, at least 679.
    pub mtu: u16,
    /// Optional link adaptation.
    pub abr: Option<Abr<'a>>,
}
impl Ldac<'_> {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if !(303_000..=990_000).contains(&self.bitrate)
            || !matches!(self.mode, 0 | 1 | 2 | 4)
            || self.mtu < 679
        {
            return Err(Error::Field);
        }
        w.u32(self.bitrate)?;
        w.u16(self.mode)?;
        w.u16(self.mtu)?;
        if let Some(abr) = self.abr {
            abr.write(w)?;
        }
        Ok(())
    }
}

/// Adaptive aptX codec initialization and feedback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adaptive<'a> {
    /// Frequency selector.
    pub frequency: u32,
    /// Negotiated packet size.
    pub mtu: u32,
    /// Channel mode.
    pub channels: u32,
    /// Minimum and maximum sink latency for modes A, B and C.
    pub latency: [[u32; 2]; 3],
    /// Codec mode.
    pub mode: u32,
    /// Input mode.
    pub input: u32,
    /// Fade duration.
    pub fade: u32,
    /// Sink capability bytes negotiated with the peer.
    pub sink: [u8; 11],
    /// Link adaptation parameters.
    pub abr: Abr<'a>,
}
impl Adaptive<'_> {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        w.u32(self.frequency)?;
        w.u32(self.mtu)?;
        w.u32(self.channels)?;
        for [lo, hi] in self.latency {
            if lo > hi {
                return Err(Error::Field);
            }
            w.u32(lo)?;
            w.u32(hi)?;
        }
        w.u32(self.mode)?;
        w.u32(self.input)?;
        w.u32(self.fade)?;
        w.bytes(&self.sink)
    }
}
