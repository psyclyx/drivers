//! Codec DMA channel groups for the audio front end.
//!
//! linux: rx_macro_get_channel_map, tx_macro_get_channel_map and
//! va_macro_get_channel_map. The caller binds each group to a DSP
//! port and keeps the corresponding macro paths active. Build these
//! descriptions while the audio paths are muted. Recheck them after
//! changing any route or mixer input.
use crate::{
    Bank, Controller, Decimator, Result, dma_input,
    error::{CONFLICT, INPUT, LINK, PATH_ERROR, RATE},
    rate_code,
};
use hw::Mmio;

/// One validated codec DMA group. Use the channel mask, popcount,
/// sample rate and resolution in AFE_PARAM_ID_CODEC_DMA_CONFIG.
/// The sample width is independent of the host container size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dma {
    mask: u8,
    rate: u32,
    width: u8,
}
impl Dma {
    /// Active channel mask within one codec DMA port.
    pub const fn mask(self) -> u8 {
        self.mask
    }
    /// Number of active channels.
    pub const fn channels(self) -> u8 {
        self.mask.count_ones() as u8
    }
    /// Samples per second.
    pub const fn rate(self) -> u32 {
        self.rate
    }
    /// Significant bits per sample.
    pub const fn width(self) -> u8 {
        self.width
    }
    pub(crate) const fn capture(mask: u8, rate: u32, width: u8) -> Result<Self> {
        if mask == 0 {
            return Err(PATH_ERROR);
        }
        if !matches!(width, 16 | 24) {
            return Err(RATE);
        }
        Ok(Self { mask, rate, width })
    }
}

pub(crate) const fn pair_mask(index: u8, inputs: u8) -> Result<u8> {
    match index {
        0 | 1 => Ok((inputs >> (2 * index)) & 3),
        2 | 3 => Ok((inputs >> (index + 2)) & 1),
        _ => Err(INPUT),
    }
}

impl<M: Mmio> Controller<M> {
    /// Describe one of the four RX DMA groups feeding RX0 through
    /// RX5. Include both mixer branches and direct sidetone filter
    /// inputs. The caller supplies a common format for the port.
    /// All active interpolators consuming it must agree.
    pub fn receive_dma(&self, index: u8, rate: u32, width: u8) -> Result<Dma> {
        self.running()?;
        let family = self.demand.rx.ok_or(LINK)?;
        if rate_code(rate)?.1 != family || !matches!(width, 16 | 24 | 32) {
            return Err(RATE);
        }
        let mut mask = pair_mask(index, self.filters.receive_inputs())?;
        for path in self.playback.iter().flatten() {
            for n in 0..6 {
                let (port, bit) = dma_input(n)?;
                if port == index
                    && let Some(format) = path.settings.port(n)
                {
                    if format != (rate, width) {
                        return Err(CONFLICT);
                    }
                    mask |= bit;
                }
            }
        }
        if mask == 0 {
            return Err(PATH_ERROR);
        }
        Ok(Dma { mask, rate, width })
    }

    /// Select a group of live decimators on one TX or VA interface.
    /// The caller assigns each decimator index to an interface using
    /// its mask bit. Gaps in the mask are retained.
    pub fn capture_dma(&self, bank: Bank, mask: u8, width: u8) -> Result<Dma> {
        self.running()?;
        let mut rate = None;
        for index in 0..8 {
            if mask & (1 << index) == 0 {
                continue;
            }
            let s = self
                .recording(Decimator { bank, index })
                .ok_or(PATH_ERROR)?;
            if rate.is_some_and(|r| r != s.rate) {
                return Err(CONFLICT);
            }
            rate = Some(s.rate);
        }
        Dma::capture(mask, rate.ok_or(PATH_ERROR)?, width)
    }
    /// Describe the three RX echo references. Linux exposes this
    /// separate capture interface at 8, 16 and 48 kHz.
    pub fn echo_dma(&self, rate: u32, width: u8) -> Result<Dma> {
        self.running()?;
        if !matches!(rate, 8_000 | 16_000 | 48_000) {
            return Err(RATE);
        }
        Dma::capture(self.echo_mask(), rate, width)
    }
}
