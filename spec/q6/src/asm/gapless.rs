//! Two alternating gapless decoder streams and partial-drain markers.
//! linux: msm-compress-q6-v2.c msm_compr_get_partial_drain_delay,
//! msm_compr_send_buffer and SND_COMPR_TRIGGER_PARTIAL_DRAIN.
use super::{
    ASM_DATA_CMD_WRITE_V2, ASM_DATA_EVENT_WRITE_DONE_V2, Completion, Format, Media, Open,
    Performance, Stream,
    codec::{self, Aac, Codec, Flac},
};
use crate::{
    Command, Direction, Encoded, Error, Reply, Result, Service,
    memory::Handle,
    pcm,
    wire::{Writer, get32, get64},
};

/// The other decoder ID in a gapless session.
pub const fn other(stream: Stream) -> Result<Stream> {
    match stream.number() {
        1 => Stream::new(stream.session(), 2),
        2 => Stream::new(stream.session(), 1),
        _ => Err(Error::Port),
    }
}

/// Supported buffered decoding modes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decoder {
    /// Gapless signed PCM.
    Pcm(pcm::Version, pcm::Format),
    /// MPEG Layer III, sample rate in hertz.
    Mp3(u32),
    /// AAC with explicit configuration.
    Aac(Aac),
    /// AC-3, sample rate in hertz.
    Ac3(u32),
    /// Enhanced AC-3, sample rate in hertz.
    Eac3(u32),
    /// FLAC with per-track block sizes and checksum.
    Flac(Flac),
}
impl Decoder {
    /// Media ID for the stream open request.
    pub const fn id(self) -> u32 {
        match self {
            Self::Pcm(v, _) => v.id(),
            Self::Mp3(_) => codec::MP3,
            Self::Aac(a) => Codec::Aac(a).id(),
            Self::Ac3(_) => codec::AC3,
            Self::Eac3(_) => codec::EAC3,
            Self::Flac(f) => Codec::Flac(f).id(),
        }
    }
    /// Output sampling rate in hertz.
    pub const fn rate(self) -> u32 {
        match self {
            Self::Pcm(_, p) => p.rate,
            Self::Mp3(hz) | Self::Ac3(hz) | Self::Eac3(hz) => hz,
            Self::Aac(a) => a.rate,
            Self::Flac(f) => f.rate,
        }
    }
    /// Optional media format command to send before any samples.
    pub const fn media(self, stream: Stream) -> Option<Media<'static>> {
        let format = match self {
            Self::Pcm(v, p) => Format::Pcm(v, p),
            Self::Aac(a) => Format::Codec(Codec::Aac(a)),
            Self::Flac(f) => Format::Codec(Codec::Flac(f)),
            _ => return None,
        };
        Some(Media {
            stream,
            direction: Direction::Playback,
            format,
            frames: 0,
        })
    }
    /// Linux's extra hold in milliseconds after the zero-length buffer
    /// returns. Two decoded frames and 25 ms of output processing are
    /// offset by a 150 ms advance. PCM needs no additional hold.
    pub const fn delay_ms(self) -> Result<u32> {
        let samples: u16 = match self {
            Self::Pcm(..) => 0,
            Self::Mp3(_) => 1152,
            Self::Aac(_) => 1024,
            Self::Ac3(_) | Self::Eac3(_) => 1536,
            Self::Flac(f) => f.block[0],
        };
        let hz = self.rate();
        if !matches!(
            hz,
            8_000
                | 11_025
                | 12_000
                | 16_000
                | 22_050
                | 24_000
                | 32_000
                | 44_100
                | 48_000
                | 64_000
                | 88_200
                | 96_000
                | 128_000
                | 144_000
                | 176_400
                | 192_000
                | 352_800
                | 384_000
        ) {
            return Err(Error::Format);
        }
        Ok((samples as u32 * 2_000 / hz + 25).saturating_sub(150))
    }
}

/// Track parameters used by a gapless decoder. The two streams share
/// an ASM session, postprocessor and processing depth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Track {
    /// Decoder selection and per-track parameters.
    pub decoder: Decoder,
    /// Processing topology.
    pub topology: u32,
    /// Processing bit depth.
    pub bits: u16,
    /// Low latency operation instead of the legacy buffering mode.
    pub low_latency: bool,
    /// Samples to discard from the beginning.
    pub initial: u32,
    /// Samples to discard from the end.
    pub trailing: u32,
}
impl Track {
    /// Form the gapless open command. Validate any separate media
    /// update before committing the open.
    pub fn open(self, stream: Stream) -> Result<Open> {
        other(stream)?;
        self.decoder.delay_ms()?;
        if !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Format);
        }
        if let Decoder::Pcm(v, p) = self.decoder {
            p.check(v)?;
            if !matches!(v, pcm::Version::V4 | pcm::Version::V5) {
                return Err(Error::Version);
            }
        }
        Ok(Open {
            stream,
            direction: Direction::Playback,
            performance: if self.low_latency {
                Performance::LowLatency
            } else {
                Performance::Legacy
            },
            bits: self.bits,
            topology: self.topology,
            media: self.decoder.id(),
            gapless: true,
            metadata: false,
            absolute: false,
        })
    }
    /// The session-wide decoder selection and processing configuration
    /// must stay stable. Media block details and trim values can change.
    pub const fn compatible(self, next: Self) -> bool {
        self.decoder.id() == next.decoder.id()
            && self.bits == next.bits
            && self.topology == next.topology
            && self.low_latency == next.low_latency
    }
}

/// Zero-byte write submitted only after EOS on an outgoing gapless
/// stream. The address still has to refer to the original mapping.
/// Ordinary DMA buffers retain their nonzero size requirement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Marker {
    /// Outgoing stream.
    pub stream: Stream,
    /// Original ASM mapping.
    pub handle: Handle,
    /// Base address of that mapping.
    pub address: u64,
}

impl Marker {
    fn check(self) -> Result<()> {
        other(self.stream)?;
        if self.handle.service() != Service::Asm {
            return Err(Error::Handle);
        }
        if !self.address.is_multiple_of(32) {
            return Err(Error::Alignment);
        }
        Ok(())
    }
    /// Decode only a gapless zero-byte WRITE_V2 with no timestamp,
    /// sequence or boundary flags.
    pub fn parse(stream: Stream, b: &[u8]) -> Result<Self> {
        if b.len() != 32 {
            return Err(Error::Length);
        }
        let result = Self {
            stream,
            address: get64(b, 0)?,
            handle: Handle::new(Service::Asm, get32(b, 8)?)?,
        };
        if b[12..].iter().any(|n| *n != 0) {
            return Err(Error::Field);
        }
        result.check()?;
        Ok(result)
    }
    /// Check the address, handle and playback direction and return
    /// the DSP status word.
    pub fn status(self, done: Completion) -> Result<u32> {
        self.check()?;
        if done.address != self.address {
            return Err(Error::Address);
        }
        if done.handle != self.handle {
            return Err(Error::Handle);
        }
        if done.capture.is_some() {
            return Err(Error::Opcode);
        }
        Ok(done.status)
    }
}
impl Command for Marker {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.check()?;
        let mut w = Writer::new(dst);
        w.u64(self.address)?;
        w.u32(self.handle.get())?;
        w.zero(20)?;
        Ok(self.stream.command(
            ASM_DATA_CMD_WRITE_V2,
            Reply::Event(ASM_DATA_EVENT_WRITE_DONE_V2),
            &w,
        ))
    }
}

#[cfg(kani)]
#[kani::proof]
fn paired_streams() {
    let p: u16 = kani::any();
    if let Ok(s) = Stream::from_port(p) {
        let peer = other(s);
        assert_eq!(peer.is_ok(), s.number() <= 2);
        if let Ok(t) = peer {
            assert_eq!(other(t), Ok(s));
            assert_ne!(t, s);
            assert_eq!(s.session(), t.session());
        }
    }
}
#[cfg(kani)]
#[kani::proof]
fn marker_completion() {
    let m = Marker {
        stream: Stream::new(3, 2).unwrap(),
        address: 0x1_0000_0120,
        handle: Handle::new(Service::Asm, 9).unwrap(),
    };
    let handle: u32 = kani::any();
    if let Ok(id) = Handle::new(Service::Asm, handle) {
        let d = Completion {
            address: kani::any(),
            handle: id,
            status: kani::any(),
            capture: None,
        };
        let r = m.status(d);
        assert_eq!(r.is_ok(), d.address == m.address && handle == 9);
        if let Ok(status) = r {
            assert_eq!(status, d.status);
        }
    }
}
