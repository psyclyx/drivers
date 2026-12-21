//! Codec DMA endpoints from apr_audio-v2.h and the downstream
//! msm_dai_q6_cdc_dma_dai table in msm-dai-q6-v2.c.
use super::{Config, Data, Interface, Kind, Media, Port};
use crate::{Error, Layout, Result};
/// Physical codec DMA endpoint. The suffix is its zero-based AFE
/// interface index. It is independent of the DSP's application ports
/// and the active channel mask within this interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodecDma {
    /// Speaker playback.
    WsaRx(u8),
    /// Speaker telemetry or echo capture.
    WsaTx(u8),
    /// Voice activation capture.
    Va(u8),
    /// RX macro playback.
    Receive(u8),
    /// TX or echo-reference capture.
    Transmit(u8),
}
impl CodecDma {
    // The RX and TX identifiers interleave. Check the family limit
    // before encoding so an oversized index cannot name another bank.
    const fn parameters(self) -> (u16, u8, &'static [u8]) {
        match self {
            Self::WsaRx(i) => (0xb000, i, &[4, 2]),
            Self::WsaTx(i) => (0xb001, i, &[4, 2, 1]),
            Self::Va(i) => (0xb021, i, &[8, 8, 8]),
            Self::Receive(i) => (0xb030, i, &[2, 2, 1, 1, 6, 1, 4, 2]),
            Self::Transmit(i) => (0xb031, i, &[3, 3, 4, 8, 8, 4]),
        }
    }
    /// Physical AFE port.
    pub const fn port(self) -> Result<Port> {
        let (base, index, widths) = self.parameters();
        if index as usize >= widths.len() {
            return Err(Error::Port);
        }
        Port::new(base + 2 * index as u16)
    }
    /// Maximum simultaneous channels on this downstream DAI.
    /// Sparse masks can use any of the eight mask positions.
    pub const fn max_channels(self) -> Result<u8> {
        let (_, index, widths) = self.parameters();
        if index as usize >= widths.len() {
            return Err(Error::Port);
        }
        Ok(widths[index as usize])
    }
    /// Construct the downstream configuration with its per-interface
    /// rate, format and channel limits. Use [`Config::linux`] directly
    /// for peers with different DAI constraints.
    pub fn linux(self, layout: Layout, media: Media, mask: u8) -> Result<Config<'static>> {
        let port = self.port()?;
        media.check()?;
        if media.channels > u16::from(self.max_channels()?)
            || u32::from(media.channels) != mask.count_ones()
        {
            return Err(Error::Channel);
        }
        let integer = matches!(
            media.rate,
            8_000 | 16_000 | 32_000 | 48_000 | 96_000 | 192_000 | 384_000
        );
        let native = matches!(
            media.rate,
            11_025 | 22_050 | 44_100 | 88_200 | 176_400 | 352_800
        );
        if !integer && (!native || matches!(self, Self::Transmit(_))) {
            return Err(Error::Format);
        }
        if matches!(self, Self::Va(_)) && media.bits == 32 {
            return Err(Error::Format);
        }
        match (media.data, self) {
            (Data::Pcm, _) | (Data::Packed16, Self::WsaTx(0)) => (),
            _ => return Err(Error::Format),
        }
        Ok(Config::linux(
            port,
            layout,
            media,
            Interface::CodecDma(mask),
        ))
    }
}
impl Port {
    /// Decode the hardware DMA endpoint, when applicable.
    pub const fn codec_dma(self) -> Option<CodecDma> {
        if !matches!(self.kind(), Kind::CodecDma) {
            return None;
        }
        let index = (self.id() & 0x0e) as u8 / 2;
        Some(match self.id() & 0xfff1 {
            0xb000 => CodecDma::WsaRx(index),
            0xb001 => CodecDma::WsaTx(index),
            0xb021 => CodecDma::Va(index),
            0xb030 => CodecDma::Receive(index),
            0xb031 => CodecDma::Transmit(index),
            _ => return None,
        })
    }
}
#[cfg(kani)]
mod proofs {
    use super::{Kind, Port};
    #[kani::proof]
    fn codec_dma_mapping() {
        let id: u16 = kani::any();
        if let Ok(port) = Port::new(id) {
            let dma = port.codec_dma();
            assert_eq!(dma.is_some(), port.kind() == Kind::CodecDma);
            if let Some(dma) = dma {
                assert_eq!(dma.port(), Ok(port));
                assert!((1..=8).contains(&dma.max_channels().unwrap()));
            }
        }
    }
}
