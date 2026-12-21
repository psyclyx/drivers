//! Shared HDMI and DisplayPort audio parameters.
//! linux: msm-dai-q6-hdmi-v2.c and codecs/msm_hdmi_codec_rx.c.
use super::{Config, Data, Extra, Interface, Kind, Media, Port, spdif};
use crate::{Error, Layout, Result};
/// Display stream, audio geometry and HDMI codec setup. The host
/// checks cable state and sink capabilities before use. Configure the
/// display transmitter with the same allocation as the AFE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Display {
    media: Media,
    controller: u8,
    stream: u8,
    allocation: u8,
    present: u8,
}
impl Display {
    /// Standard CEA allocations for two through eight channels and the
    /// corresponding display sample-present mask.
    pub const fn channels(n: u16) -> Result<(u8, u8)> {
        match n {
            2 => Ok((0x00, 0)),
            3 => Ok((0x02, 3)),
            4 => Ok((0x06, 7)),
            5 => Ok((0x0a, 7)),
            6 => Ok((0x0b, 7)),
            7 => Ok((0x12, 15)),
            8 => Ok((0x13, 15)),
            _ => Err(Error::Channel),
        }
    }
    /// Select DP controller 0 or 1, or HDMI controller 2, and
    /// stream 0 or 1. Supports 16- or 24-bit samples.
    pub fn new(media: Media, controller: u8, stream: u8) -> Result<Self> {
        if !spdif::rate(media.rate)
            || !matches!(media.bits, 16 | 24)
            || !matches!(
                media.data,
                Data::Pcm | Data::NonLinear | Data::Pcm60958 | Data::NonLinear60958
            )
        {
            return Err(Error::Format);
        }
        if controller > 2 || stream > 1 {
            return Err(Error::Field);
        }
        let (allocation, present) = Self::channels(media.channels)?;
        Ok(Self {
            media,
            controller,
            stream,
            allocation,
            present,
        })
    }
    /// Override the default speaker assignment and sample packet mask.
    /// The caller checks the enabled speakers against sink capabilities.
    pub const fn custom(self, allocation: u8, present: u8) -> Result<Self> {
        if allocation > 0x32 || present > 0x0f {
            return Err(Error::Channel);
        }
        Ok(Self {
            allocation,
            present,
            ..self
        })
    }
    /// Video transmitter index.
    pub const fn controller(self) -> u8 {
        self.controller
    }
    /// MST stream index.
    pub const fn stream(self) -> u8 {
        self.stream
    }
    /// PCM or IEC 60958 timing.
    pub const fn media(self) -> Media {
        self.media
    }
    /// CEA channel allocation.
    pub const fn allocation(self) -> u8 {
        self.allocation
    }
    /// HDMI packet sample-present mask.
    pub const fn sample_present(self) -> u8 {
        self.present
    }
    /// Index pair programmed before sending the port configuration.
    pub const fn indices(self) -> Extra<'static> {
        Extra::Display(self.stream as u32, self.controller as u32)
    }
    /// Downstream timing payload for an AFE display port.
    pub fn config(self, port: Port, layout: Layout) -> Result<Config<'static>> {
        if port.kind() != Kind::Display {
            return Err(Error::Port);
        }
        Ok(Config::linux(
            port,
            layout,
            self.media,
            Interface::Display(u16::from(self.allocation)),
        ))
    }
}
#[cfg(kani)]
#[kani::proof]
fn supported_channels() {
    let n: u16 = kani::any();
    let layout = Display::channels(n);
    assert_eq!(layout.is_ok(), (2..=8).contains(&n));
    if let Ok((id, mask)) = layout {
        assert!(id <= 0x13 && mask <= 15);
        assert_eq!(id == 0, n == 2);
    }
}
