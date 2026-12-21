//! Audio front end device descriptors.
//! linux: apr_audio-v2.h union afe_port_config and q6afe.c
//! __afe_port_start, afe_spdif_port_start and afe_tdm_port_start.
use super::{
    AFE_PARAM_ID_CODEC_DMA_CONFIG, AFE_PARAM_ID_USB_AUDIO_CONFIG, Extra, Kind, Options, Port,
};
use crate::{Command, Encoded, Error, Layout, Result, wire::Writer};
/// Size of the downstream union afe_port_config. Its longest member
/// carries the LC3 encoder configuration. Other builds use a smaller
/// union or the unpadded parameter size.
pub const MODE_BYTES: u16 = 204;
/// AFE sample framing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Data {
    /// Linear PCM.
    Pcm = 0,
    /// Non-linear frames.
    NonLinear = 1,
    /// IEC 60958 framed PCM.
    Pcm60958 = 2,
    /// IEC 60958 non-linear frames or compressed SlimBus.
    NonLinear60958 = 3,
    /// Packed 16-bit samples.
    Packed16 = 6,
    /// Generic compressed data.
    Compressed = 8,
    /// DSD over PCM with marker.
    Dop = 9,
    /// Native DSD.
    Dsd = 10,
}

/// Physical port timing and sample layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Media {
    /// Sampling frequency in hertz.
    pub rate: u32,
    /// Significant bits.
    pub bits: u16,
    /// Active channels.
    pub channels: u16,
    /// Frame encoding.
    pub data: Data,
}

impl Media {
    pub(super) fn check(self) -> Result<()> {
        if self.rate == 0 || !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Format);
        }
        if !(1..=32).contains(&self.channels) {
            return Err(Error::Channel);
        }
        Ok(())
    }
}
/// USB endpoint identifiers and timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Usb {
    /// Device and stream token for the offload service.
    pub token: u32,
    /// Big-endian device samples.
    pub big_endian: bool,
    /// Service interval in microseconds.
    pub interval: u32,
}

impl Usb {
    /// Send these parameters in order before the port configuration.
    pub const fn setup(self, port: Port, layout: Layout) -> [Options<'static>; 3] {
        [
            Options {
                port,
                layout,
                value: Extra::UsbDevice(self.token),
            },
            Options {
                port,
                layout,
                value: Extra::UsbEndian(self.big_endian),
            },
            Options {
                port,
                layout,
                value: Extra::UsbInterval(self.interval),
            },
        ]
    }
}
/// Auxiliary PCM line parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pcm {
    /// Auxiliary mode.
    pub aux: bool,
    /// Generate the sync signal.
    pub internal: bool,
    /// Frame length code, 0 through 5 for 8 through 256 bits.
    pub frame: u16,
    /// A-law, µ-law or linear, 0 through 2 unpadded and 3 through 5 padded.
    pub quantization: u16,
    /// Enable output control for a shared data line.
    pub drive: bool,
    /// One-based slot number per channel, zero for unused channels.
    pub slots: [u16; 4],
}

/// TDM timing and slot assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tdm {
    /// Short bit, long or short slot sync, 0 through 2.
    pub sync: u16,
    /// Generate the sync signal.
    pub internal: bool,
    /// Slots per frame.
    pub slots: u16,
    /// Enable data output.
    pub drive: bool,
    /// Invert sync.
    pub invert: bool,
    /// Delay in bit clocks.
    pub delay: u16,
    /// Bits per slot.
    pub width: u16,
    /// Active slot bitmap.
    pub mask: u32,
}

impl Tdm {
    pub(super) fn check(self) -> Result<()> {
        if self.sync > 2
            || self.delay > 2
            || !(1..=32).contains(&self.slots)
            || !matches!(self.width, 16 | 24 | 32)
            || self.mask == 0
            || self.mask.leading_zeros() + u32::from(self.slots) < 32
        {
            return Err(Error::Field);
        }
        Ok(())
    }
}
/// Interface-specific parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interface<'a> {
    /// Integrated codec active channel mask.
    CodecDma(u8),
    /// Multichannel line selection and internal word select.
    I2s(u16, bool),
    /// Member I²S ports and line selections, internal word select.
    MetaI2s(&'a [(Port, u16)], bool),
    /// Digital microphone channel mode.
    Dmic(u16),
    /// Auxiliary PCM bus.
    Aux(Pcm),
    /// HDMI or DisplayPort channel allocation.
    Display(u16),
    /// Frame bytes, jitter allowance, low and high watermarks, interleaving.
    Proxy(u16, u16, u16, u16, bool),
    /// Internal Bluetooth SCO, A2DP or FM.
    Internal,
    /// Device index (0 or 1) and unique shared channel numbers (128 to 255).
    Slimbus(u16, &'a [u8]),
    /// S/PDIF v2 source selector.
    Spdif(u32),
    /// USB offload.
    Usb(Usb),
    /// Timer-driven or faster-than-real-time.
    Pseudo(bool),
    /// Time-division multiplexing.
    Tdm(Tdm),
}

impl Interface<'_> {
    /// Hardware family used by this descriptor.
    pub const fn kind(self) -> Kind {
        match self {
            Self::CodecDma(_) => Kind::CodecDma,
            Self::I2s(..) => Kind::I2s,
            Self::MetaI2s(..) => Kind::MetaI2s,
            Self::Dmic(_) => Kind::Dmic,
            Self::Aux(_) => Kind::Aux,
            Self::Display(_) => Kind::Display,
            Self::Proxy(..) => Kind::Proxy,
            Self::Internal => Kind::Internal,
            Self::Slimbus(..) => Kind::Slimbus,
            Self::Spdif(_) => Kind::Spdif,
            Self::Usb(_) => Kind::Usb,
            Self::Pseudo(_) => Kind::Pseudo,
            Self::Tdm(_) => Kind::Tdm,
        }
    }
    /// Parameter identifier in AFE_MODULE_AUDIO_DEV_INTERFACE.
    pub const fn parameter(self) -> u32 {
        match self.kind() {
            Kind::I2s => 0x0001_020d,
            Kind::MetaI2s => 0x0001_02c5,
            Kind::Dmic => 0x0001_020f,
            Kind::Aux => 0x0001_020e,
            Kind::Display => 0x0001_0210,
            Kind::Proxy => super::AFE_PARAM_ID_RT_PROXY_CONFIG,
            Kind::Internal => 0x0001_0211,
            Kind::Slimbus => super::slimbus::AFE_PARAM_ID_SLIMBUS_CONFIG,
            Kind::Spdif => super::spdif::CONFIG,
            Kind::Usb => AFE_PARAM_ID_USB_AUDIO_CONFIG,
            Kind::Pseudo => 0x0001_0219,
            Kind::Tdm => 0x0001_029d,
            Kind::CodecDma => AFE_PARAM_ID_CODEC_DMA_CONFIG,
        }
    }
    pub(super) fn write(self, m: Media, w: &mut Writer<'_>) -> Result<()> {
        m.check()?;
        let Media {
            rate,
            bits,
            channels,
            data,
        } = m;
        let fmt = data as u16;
        w.u32(if matches!(self, Self::Spdif(_)) { 2 } else { 1 })?;
        match self {
            Self::CodecDma(mask) => {
                if mask.count_ones() != u32::from(channels) {
                    return Err(Error::Channel);
                }
                if !matches!(data, Data::Pcm | Data::Packed16) {
                    return Err(Error::Format);
                }
                w.u32(rate)?;
                words(w, &[bits, fmt, channels, u16::from(mask)])
            }
            Self::I2s(mode, internal) => {
                if !matches!(mode, 1..=19) || i2s_channels(mode)? != channels.max(2) {
                    return Err(Error::Channel);
                }
                words(
                    w,
                    &[bits, mode, u16::from(channels != 1), u16::from(internal)],
                )?;
                w.u32(rate)?;
                words(w, &[fmt, 0])
            }
            Self::MetaI2s(members, internal) => {
                if members.is_empty() || members.len() > 4 {
                    return Err(Error::Length);
                }
                let mut ids = [u16::MAX; 4];
                let mut modes = [0; 4];
                let mut count = 0;
                for (i, &(p, mode)) in members.iter().enumerate() {
                    if !matches!(p.id(), 0x1000 | 0x1002 | 0x1004 | 0x1006) || ids.contains(&p.id())
                    {
                        return Err(Error::Port);
                    }
                    ids[i] = p.id();
                    modes[i] = mode;
                    count += i2s_channels(mode)?;
                }
                if count != channels {
                    return Err(Error::Channel);
                }
                words(w, &[bits, u16::from(internal)])?;
                w.u32(rate)?;
                words(w, &ids)?;
                words(w, &modes)?;
                words(w, &[fmt, 0])
            }
            Self::Dmic(mode) => {
                let n = match mode {
                    1..=4 => 1,
                    5 | 6 => 2,
                    7 => 4,
                    _ => return Err(Error::Field),
                };
                if n != channels || data != Data::Pcm {
                    return Err(Error::Format);
                }
                words(w, &[bits, mode])?;
                w.u32(rate)
            }
            Self::Aux(p) => {
                p.check(m)?;
                words(
                    w,
                    &[
                        u16::from(p.aux),
                        u16::from(p.internal),
                        p.frame,
                        p.quantization,
                        u16::from(p.drive),
                        0,
                    ],
                )?;
                w.u32(rate)?;
                words(w, &[bits, channels])?;
                words(w, &p.slots)
            }
            Self::Display(allocation) => {
                if channels > 8 || allocation > 0xff {
                    return Err(Error::Channel);
                }
                words(w, &[fmt, allocation])?;
                w.u32(rate)?;
                words(w, &[bits, 0])
            }
            Self::Proxy(frame, jitter, low, high, interleaved) => {
                super::proxy::check(m, frame, jitter)?;
                words(w, &[bits, u16::from(interleaved), frame, jitter, low, high])?;
                w.u32(rate)?;
                words(w, &[channels, 0])
            }
            Self::Internal => {
                if data != Data::Pcm || channels > 2 {
                    return Err(Error::Format);
                }
                words(w, &[channels, bits])?;
                w.u32(rate)
            }
            Self::Slimbus(index, map) => {
                super::slimbus::channels(index, channels, map)?;
                words(w, &[index, bits, fmt, channels])?;
                w.bytes(map)?;
                w.zero(8 - map.len())?;
                w.u32(rate)
            }
            Self::Spdif(source) => {
                super::spdif::validate(m, source)?;
                w.u32(rate)?;
                words(w, &[fmt, channels, bits, 0])?;
                w.u32(source)
            }
            Self::Usb(usb) => {
                w.u32(rate)?;
                words(w, &[bits, channels, fmt, 0])?;
                w.u32(usb.token)?;
                w.u32(u32::from(usb.big_endian))?;
                w.u32(usb.interval)
            }
            Self::Pseudo(timer) => {
                words(w, &[bits, channels, fmt, u16::from(timer)])?;
                w.u32(rate)
            }
            Self::Tdm(t) => {
                t.check()?;
                w.u32(u32::from(channels))?;
                w.u32(rate)?;
                w.u32(u32::from(bits))?;
                words(
                    w,
                    &[
                        fmt,
                        t.sync,
                        u16::from(t.internal),
                        t.slots,
                        u16::from(t.drive),
                        u16::from(t.invert),
                        t.delay,
                        t.width,
                    ],
                )?;
                w.u32(t.mask)
            }
        }
    }
}
// apr_audio-v2.h AFE_PORT_I2S_SD0 through AFE_PORT_I2S_8CHS_2.
const I2S_LINES: [u8; 19] = [
    1, 2, 4, 8, 0x03, 0x0c, 0x07, 0x0f, 0x1f, 0x3f, 0x7f, 0xff, 0x10, 0x20, 0x40, 0x80, 0x30, 0xc0,
    0xf0,
];
/// Serial data line mask for an MI2S channel mode. SD0 is bit zero.
pub const fn i2s_lines(mode: u16) -> Result<u8> {
    if mode == 0 || mode as usize > I2S_LINES.len() {
        return Err(Error::Field);
    }
    Ok(I2S_LINES[mode as usize - 1])
}
/// Channel-mode selector for a supported MI2S serial line group.
pub fn i2s_mode(lines: u8) -> Result<u16> {
    I2S_LINES
        .iter()
        .position(|&entry| entry == lines)
        .map(|i| i as u16 + 1)
        .ok_or(Error::Field)
}
fn i2s_channels(mode: u16) -> Result<u16> {
    Ok(i2s_lines(mode)?.count_ones() as u16 * 2)
}
pub(super) fn words(w: &mut Writer<'_>, values: &[u16]) -> Result<()> {
    for &value in values {
        w.u16(value)?;
    }
    Ok(())
}
/// Configure one port before starting it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Physical interface.
    pub port: Port,
    /// Negotiated parameter header.
    pub layout: Layout,
    /// Timing and frame format.
    pub media: Media,
    /// Interface-specific configuration.
    pub interface: Interface<'a>,
    /// Padded firmware parameter size or None for exact length.
    pub padded: Option<u16>,
}

impl<'a> Config<'a> {
    /// Construct the configuration as sent by the downstream driver.
    pub const fn linux(port: Port, layout: Layout, media: Media, interface: Interface<'a>) -> Self {
        let padded = match interface {
            Interface::Spdif(_) | Interface::Tdm(_) => None,
            _ => Some(MODE_BYTES),
        };
        Self {
            port,
            layout,
            media,
            interface,
            padded,
        }
    }
}
impl Command for Config<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if self.port.kind() != self.interface.kind() {
            return Err(Error::Port);
        }
        if matches!(self.interface, Interface::Spdif(1..))
            && self.port.direction() == crate::Direction::Playback
        {
            return Err(Error::Field);
        }
        self.port
            .one(self.layout, dst, self.interface.parameter(), |w| {
                let start = w.len();
                self.interface.write(self.media, w)?;
                if let Some(n) = self.padded {
                    let pad = usize::from(n)
                        .checked_sub(w.len() - start)
                        .ok_or(Error::Length)?;
                    if !n.is_multiple_of(4) {
                        return Err(Error::Alignment);
                    }
                    w.zero(pad)?;
                }
                Ok(())
            })
    }
}
