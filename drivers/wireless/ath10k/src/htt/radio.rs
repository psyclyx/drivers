//! Receive PHY metadata and passive monitor delivery.
//!
//! linux: ath10k/htt_rx.c ath10k_htt_rx_h_ppdu, ath10k_htt_rx_h_rates,
//! ath10k_htt_rx_h_signal, rx_desc.h struct rx_ppdu_start and
//! hw.h ath10k_hw_rate_ofdm, ath10k_hw_rate_cck.
use super::{Attention, Format, Info, Received, wire::offset};
use crate::{
    Fault, Invalid, Result,
    error::{FRAME, Flaw},
};
use hw::{ByteSource, DmaBuffer};
use wlan::{
    Band, Channel, Width,
    radiotap::{Ampdu, Encoding, Flags, Rate, Status},
};

/// Receive signal metadata from the beginning of a PPDU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Signal {
    /// Primary 20 MHz RSSI by chain, above the current noise floor.
    pub chains: [Option<i8>; 4],
    /// Combined hardware RSSI.
    pub combined: Option<i8>,
    /// Legacy rate in units of 500 kbps.
    pub legacy: Option<u8>,
    /// Short CCK preamble.
    pub short: bool,
    /// Legacy CCK selection.
    pub cck: bool,
    /// High or very high throughput parameters.
    pub rate: Option<Rate>,
}
fn sample(raw: u8) -> Option<i8> {
    (raw != 0x80).then_some(raw.cast_signed())
}
pub(crate) fn legacy(code: u8, cck: bool) -> Option<u8> {
    let n = usize::from(code & 7);
    if cck {
        [22, 11, 4, 2, 22, 11, 4, 0]
            .get(n)
            .copied()
            .filter(|&v| v != 0)
    } else {
        Some([96, 48, 24, 12, 108, 72, 36, 18][n])
    }
}
impl Signal {
    /// Decode the 40-byte PPDU start section. The descriptor owner must
    /// check FIRST_MPDU and complete DMA acquisition first.
    pub fn decode(b: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        if b.len().saturating_sub(at) < 40 {
            return Err(Fault::Packet(Flaw::Signal(b.len().saturating_sub(at))).into());
        }
        let mut result = Self {
            chains: core::array::from_fn(|i| sample(b.u8_at(at + i * 4))),
            combined: sample(b.u8_at(at + 16)),
            legacy: None,
            short: false,
            cck: false,
            rate: None,
        };
        let sig = b.u8_at(at + 20);
        let first = b.u32_at(at + 24);
        let second = b.u32_at(at + 28);
        result.rate = match b.u8_at(at + 23) {
            4 => {
                result.cck = sig & 16 != 0;
                result.legacy = legacy(sig, result.cck);
                result.short = result.cck && sig & 4 != 0 && result.legacy.is_some();
                None
            }
            8 | 9 => {
                let mcs = (first & 31) as u8;
                Some(Rate {
                    encoding: Encoding::Ht,
                    mcs: Some(mcs),
                    streams: Some(mcs / 8 + 1),
                    width: Some(if first & 128 != 0 {
                        Width::Mhz40
                    } else {
                        Width::Mhz20
                    }),
                    guard_ns: Some(if second & 128 != 0 { 400 } else { 800 }),
                })
            }
            12 | 13 => {
                let group = first >> 4 & 63;
                let mcs = (second >> 4 & 15) as u8;
                let known = matches!(group, 0 | 63) && mcs <= 9;
                let nsts = (first >> 10 & 7) as u8;
                let streams = if first & 8 == 0 {
                    nsts + 1
                } else {
                    (nsts >> 2) + 1
                };
                Some(Rate {
                    encoding: Encoding::Vht,
                    mcs: known.then_some(mcs),
                    streams: known.then_some(streams),
                    width: Some(match first & 3 {
                        0 => Width::Mhz20,
                        1 => Width::Mhz40,
                        2 => Width::Mhz80,
                        _ => Width::Mhz160,
                    }),
                    guard_ns: Some(if second & 1 != 0 { 400 } else { 800 }),
                })
            }
            _ => None,
        };
        Ok(result)
    }
    fn status(self, channel: Channel, floor: i8) -> Status {
        let mut status = Status {
            frequency: Some(channel.mhz()),
            noise: Some(floor),
            signal: self.combined.map(|value| floor.saturating_add(value)),
            legacy: self.legacy,
            rate: self.rate,
            ..Status::default()
        };
        status.channel_flags = match channel.band() {
            Band::Ghz2 => 0x80,
            Band::Ghz5 => 0x100,
            Band::Ghz6 => 0,
        } | if self.cck { 0x20 } else { 0x40 };
        if self.short {
            status.flags |= Flags::SHORT;
        }
        status
    }
}
/// A PPDU metadata stream. Use one per ordered receive stream. Reset
/// it on channel changes or transport loss.
#[derive(Debug, Clone, Copy)]
pub struct Stream {
    floor: i8,
    reference: u32,
    current: Option<Status>,
}
impl Stream {
    /// linux: ATH10K_DEFAULT_NOISE_FLOOR.
    pub const LINUX: Self = Self::new(-95);
    /// Use the latest measured noise floor in dBm.
    #[must_use]
    pub const fn new(floor: i8) -> Self {
        Self {
            floor,
            reference: 0,
            current: None,
        }
    }
    /// Update the calibrated noise floor for subsequent PPDUs.
    pub fn noise(&mut self, dbm: i8) {
        self.floor = dbm;
    }
    /// End a fragmented PPDU when switching receive contexts.
    pub fn reset(&mut self) {
        self.current = None;
        self.reference = self.reference.wrapping_add(1);
    }
    fn advance(&mut self, info: Info, signal: Option<Signal>, channel: Channel) -> Option<Status> {
        if info.offloaded {
            return None;
        }
        if info.first && info.attention.contains(Attention::FIRST_MPDU) {
            if self.current.is_some() {
                self.reset();
            }
            self.current = signal.map(|v| v.status(channel, self.floor));
        }
        let mut status = self.current?;
        if status.frequency != Some(channel.mhz()) {
            self.reset();
            return None;
        }
        let end = info.attention.contains(Attention::LAST_MPDU);
        status.ampdu = Some(Ampdu {
            reference: self.reference,
            flags: 4 | if end { 8 } else { 0 },
            crc: None,
        });
        status.tsf = info.timestamp.map(u64::from);
        if info.format == Format::Raw {
            status.flags |= Flags::FCS;
        }
        if info.attention.contains(Attention::FCS_ERR) {
            status.flags |= Flags::BAD_FCS;
        }
        if info.attention.contains(Attention::FRAGMENT) {
            status.flags |= Flags::FRAGMENT;
        }
        if end && info.last {
            self.reset();
        }
        Some(status)
    }
    /// Observe one MSDU. Returns no status for compact offload or
    /// missing PPDU context. The TSF is a low 32-bit end timestamp and
    /// only available on the last MPDU. Observe each delivery once,
    /// including damaged frames, to preserve PPDU boundaries.
    pub fn observe<D: DmaBuffer>(
        &mut self,
        rx: &Received<'_, D>,
        channel: Channel,
    ) -> Result<Option<Status>> {
        if !rx.profile.phy() {
            self.reset();
            return Ok(None);
        }
        Ok(self.advance(rx.info(), rx.signal()?, channel))
    }
}
impl<D: DmaBuffer> Received<'_, D> {
    /// Read first-MPDU PHY metadata from an already acquired DMA slot.
    pub fn signal(&self) -> Result<Option<Signal>> {
        let info = self.info();
        if !self.profile.phy()
            || info.offloaded
            || !info.first
            || !info.attention.contains(Attention::FIRST_MPDU)
        {
            return Ok(None);
        }
        self.decode_signal(offset::PPDU_START).map(Some)
    }
    /// Write a radiotap header followed by a complete, intact raw MPDU.
    /// Compact, decapsulated and failed frames remain unavailable here.
    /// Use the status obtained from [`Stream::observe`] for this MSDU.
    pub fn radiotap(&self, status: Status, dst: &mut [u8]) -> Result<usize> {
        let info = self.info();
        if info.format != Format::Raw
            || !info.first
            || !info.last
            || info.len < 4
            || info.attention.failed()
            || !status.flags.contains(Flags::FCS)
            || status.flags.contains(Flags::PAD)
            || status.corrupt()
        {
            return Err(FRAME);
        }
        let n = usize::from(info.len);
        let cap = dst.len().checked_sub(n).ok_or(Invalid::Space)?;
        let header = status.encode(&mut dst[..cap]).map_err(|e| match e {
            wlan::Error::Space => Invalid::Space,
            _ => Invalid::Parameter,
        })?;
        self.copy(&mut dst[header..])?;
        Ok(header + n)
    }
}
