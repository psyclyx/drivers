//! AFE compressed SlimBus paths. linux: q6afe.c __afe_port_start,
//! q6afe_load_avcs_modules and q6afe_send_{enc,dec}_config.
//!
//! A [Program] is an ordered set of port updates for a specific
//! packetizer or depacketizer. Configure the SlimBus transport,
//! resolve dynamic modules where required, then send each update as
//! its own parameter command before starting the port.
use super::{Config, Data, Interface, Kind, Media, Port};
use crate::{
    Command, Direction, Encoded, Error, Id, Layout, Result,
    avcs::modules::{Load, Module},
    wire::Writer,
};
mod codec;
mod data;
mod decode;
pub mod lc3;
pub use codec::Encoder;
pub use data::{Abr, Adaptive, Celt, Custom, FrameControl, Ldac, Sbc};
pub use decode::{Decoder, Presentation};

/// Generic packetizer, used for classic Bluetooth.
pub const COP: u32 = 0x0001_322a;
/// Low energy packetizer.
pub const COP_V2: u32 = 0x0001_32f9;
/// Encoder module.
pub const ENCODER: u32 = 0x0001_3229;
/// Decoder module.
pub const DECODER: u32 = 0x0001_3231;
/// Generic depacketizer for LDAC feedback.
pub const UNPACK: u32 = 0x0001_3233;
/// Depacketizer for classic Bluetooth.
pub const UNPACK_V1: u32 = 0x0001_32e9;
/// Low energy depacketizer.
pub const UNPACK_V2: u32 = 0x0001_32fc;
/// PCM processing domain of the compressed endpoint.
pub const MEDIA: Id = Id::new(0x0001_02a6, 0x0001_02a7);
/// Rate matching on a conversational endpoint.
pub const MATCH: Id = Id::new(0x0001_02a6, 0x0001_02be);
/// Adaptive feedback routing between codec modules.
pub const COMMUNICATION: u32 = 0x0001_323d;
/// Packed COP v2 stream map and channel location masks.
pub const STREAM_INFO: u32 = 0x0001_32fd;
/// Encoder media ID.
pub const ENCODE: Id = Id::new(ENCODER, 0x0001_322b);
/// Decoder media ID.
pub const DECODE: Id = Id::new(DECODER, 0x0001_3234);
/// Encoder configuration block.
pub const BLOCK: Id = Id::new(ENCODER, 0x0001_322c);
/// SBC format.
pub const SBC: u32 = 0x0001_0bf2;
/// aptX HD format.
pub const HD: u32 = 0x0001_3200;
/// Adaptive aptX format.
pub const ADAPTIVE: u32 = 0x0001_3204;
/// AptX adaptive speech format.
pub const SPEECH: u32 = 0x0001_3208;
/// Low complexity communication codec.
pub const LC3: u32 = 0x0001_337e;
/// LDAC encoder.
pub const LDAC: u32 = 0x0001_3224;
/// CELT encoder.
pub const CELT: u32 = 0x0001_3221;

/// Link feedback configuration shared by the two directions.
/// The encoder receives the decoder's transmissions on the same key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    /// Enable the link quality channel.
    pub enabled: bool,
    /// Communication instance selected for this link.
    pub instance: u32,
}
impl Feedback {
    fn write(self, w: &mut Writer<'_>, receiver: bool) -> Result<()> {
        w.u32(u32::from(receiver))?;
        w.u32(u32::from(self.enabled))?;
        w.u32(0x0001_32e2)?;
        w.u32(self.instance)
    }
}

/// Adaptive speech mode. Both words are provided by the negotiated profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Speech {
    /// Speech mode selector.
    pub mode: u32,
    /// DSP byte-swap control.
    pub swapping: u32,
}
#[derive(Clone, Copy)]
enum Value<'a> {
    Word(u32),
    Pair(u32, u32),
    Media(Media),
    Feedback(Feedback),
    Encoder(&'a Encoder<'a>),
    Table(Abr<'a>),
    Adaptive(&'a Adaptive<'a>),
    Decode(&'a Decoder<'a>),
    Presentation(Presentation<'a>),
    ToAir(&'a lc3::Encoder<'a>),
    FromAir(&'a lc3::Decoder<'a>),
    Streams(&'a [lc3::Stream]),
}
impl Value<'_> {
    fn write(self, module: u32, w: &mut Writer<'_>) -> Result<()> {
        match self {
            Self::Word(v) => w.u32(v),
            Self::Pair(a, b) => {
                w.u32(a)?;
                w.u32(b)
            }
            Self::Media(m) => {
                w.u32(1)?;
                w.u32(m.rate)?;
                w.u16(m.bits)?;
                w.u16(m.channels)?;
                w.u32(0)
            }
            Self::Encoder(v) => v.write(w),
            Self::Feedback(v) => v.write(w, module == ENCODER),
            Self::Table(v) => v.table(w),
            Self::Adaptive(v) => v.write(w),
            Self::Decode(v) => v.write(w),
            Self::Presentation(v) => v.write(w),
            Self::ToAir(v) => v.write(w),
            Self::FromAir(v) => v.write(w),
            Self::Streams(v) => lc3::streams(w, v),
        }
    }
}
/// A parameter with a packed value. Send one per command. The
/// firmware counts unaligned payloads in bytes, without trailing pad.
#[derive(Clone, Copy)]
pub struct Control<'a> {
    port: Port,
    layout: Layout,
    id: Id,
    value: Value<'a>,
}
impl Control<'_> {
    /// Parameter identity independent of firmware header selection.
    pub const fn id(self) -> Id {
        self.id
    }
}
impl Command for Control<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.port.target().one(self.layout, dst, self.id, |w| {
            self.value.write(self.id.module, w)
        })
    }
}

const MAX: usize = 12;
/// A fixed-capacity path configuration. Caller-owned codec and bus data
/// stay borrowed for retries. A PCM processing format is independent
/// of the transport slot count and sample container width.
pub struct Program<'a> {
    transport: Config<'a>,
    load: Load,
    settings: [(Id, Value<'a>); MAX],
    count: usize,
    mono: Option<Id>,
}
impl<'a> Program<'a> {
    fn new(mut transport: Config<'a>, pcm: Media, load: Load, dir: Direction) -> Result<Self> {
        let Interface::Slimbus(device, slots) = transport.interface else {
            return Err(Error::Port);
        };
        if transport.port.kind() != Kind::Slimbus || transport.port.direction() != dir {
            return Err(Error::Port);
        }
        super::slimbus::channels(device, transport.media.channels, slots)?;
        transport.media.check()?;
        pcm.check()?;
        if pcm.data != Data::Pcm {
            return Err(Error::Format);
        }
        transport.media.data = Data::NonLinear60958;
        Ok(Self {
            transport,
            load,
            settings: [(MEDIA, Value::Word(0)); MAX],
            count: 0,
            mono: None,
        })
    }
    fn push(&mut self, id: Id, value: Value<'a>) -> Result<()> {
        let slot = self.settings.get_mut(self.count).ok_or(Error::Length)?;
        *slot = (id, value);
        self.count += 1;
        Ok(())
    }
    /// Transport timing, with the SlimBus compressed flag selected.
    pub const fn transport(&self) -> Config<'a> {
        self.transport
    }
    /// Core v5 and above require this dynamic module request.
    pub const fn load(&self) -> Load {
        self.load
    }
    /// Ordered parameter writes.
    pub fn controls(&self) -> impl ExactSizeIterator<Item = Control<'a>> + '_ {
        self.settings[..self.count]
            .iter()
            .map(|&(id, value)| Control {
                port: self.transport.port,
                layout: self.transport.layout,
                id,
                value,
            })
    }
    /// Runtime switch on classic or adaptive aptX and LC3.
    /// Channel mode uses the downstream selectors zero, one or two.
    pub fn channel_mode(&self, mode: u32) -> Result<Control<'a>> {
        if mode > 2 {
            return Err(Error::Field);
        }
        Ok(Control {
            port: self.transport.port,
            layout: self.transport.layout,
            id: self.mono.ok_or(Error::Format)?,
            value: Value::Word(mode),
        })
    }
}
