//! MI2S and TDM pin geometry, bit clocks and per-port AFE programming.
//!
//! Each MI2S line carries two physical slots even for a mono stream.
//! TDM uses a slot mask and an ordered table of byte offsets. These
//! descriptors describe a single TDM data line. Supply any lane group,
//! routing and pin controls separately.
//!
//! linux: holi.c get_mi2s_bits_per_sample, update_mi2s_clk_val and
//! TDM hw_params, msm-dai-q6-v2.c tdm_param_set_slot_mask,
//! q6afe.c afe_tdm_port_start.
mod clock;
use crate::{
    Error, Invalid, Result,
    error::{ENDPOINT, request},
};
pub use clock::BitClocks;
use q6::{Direction, Layout, afe};
use serial_audio::{Endpoint, Frame, Idle, Sync, Timing};

const SLOT: Error = Error::Invalid(Invalid::Slot);

/// TDM physical interface and sample alignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tdm {
    /// Physical frame, up to 32 slots.
    pub frame: Frame,
    /// Source word sync from LPASS.
    pub provider: bool,
    /// Enable TDM data output control.
    pub drive: bool,
    /// Align sample words to the low end of each slot.
    pub lsb: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    Mi2s {
        mode: u16,
        lines: u8,
    },
    Tdm {
        sync: u16,
        drive: bool,
        lsb: bool,
        offsets: [u16; 32],
    },
}
/// One directional stream. The plan owns its offset table and
/// constrains the wire descriptors, clock and pin masks together.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    frame: Frame,
    provider: bool,
    media: afe::Media,
    mask: u32,
    protocol: Protocol,
}

impl Tdm {
    /// Assign channels to distinct physical slots in interleaved PCM order.
    /// `bits` counts significant bits. Slot width may include padding.
    pub fn plan(self, bits: u8, slots: &[u8]) -> Result<Plan> {
        let frame = self.frame;
        if slots.is_empty()
            || slots.len() > 32
            || frame.slots() > 32
            || !matches!(frame.width(), 16 | 24 | 32)
            || !matches!(bits, 16 | 24 | 32)
            || !frame.fits(bits)
        {
            return Err(SLOT);
        }
        let sync = match frame.timing().sync {
            Sync::Bit => 0,
            Sync::Long => 1,
            Sync::Slot => 2,
            Sync::I2s => return Err(ENDPOINT),
        };
        let mask = frame.bitmap(slots.iter().copied()).map_err(|_| SLOT)?;
        let mut offsets = [u16::MAX; 32];
        for (&slot, offset) in slots.iter().zip(&mut offsets) {
            *offset = frame.byte_offset(slot).map_err(|_| SLOT)?;
        }
        Ok(Plan {
            frame,
            provider: self.provider,
            media: afe::Media {
                rate: frame.rate(),
                bits: u16::from(bits),
                channels: slots.len() as u16,
                data: afe::Data::Pcm,
            },
            mask: mask as u32,
            protocol: Protocol::Tdm {
                sync,
                drive: self.drive,
                lsb: self.lsb,
                offsets,
            },
        })
    }
}

impl Plan {
    /// Build a mono or multichannel MI2S interface. Each set bit of
    /// `lines` selects SD0 through SD7. The AFE assigns one stereo pair
    /// per enabled pin, except for mono on a single pin. S24_LE and
    /// S24_3LE both use 32 clocks per physical sample.
    pub fn mi2s(media: afe::Media, lines: u8, provider: bool) -> Result<Self> {
        let mode = afe::i2s_mode(lines).map_err(request)?;
        if media.data != afe::Data::Pcm
            || media.channels == 0
            || u32::from(media.channels.max(2)) != 2 * lines.count_ones()
        {
            return Err(ENDPOINT);
        }
        let width = match media.bits {
            16 => 16,
            24 | 32 => 32,
            _ => return Err(ENDPOINT),
        };
        let frame = Frame::new(Timing::I2S, media.rate, 2, width).map_err(|_| ENDPOINT)?;
        Ok(Self {
            frame,
            provider,
            media,
            mask: 3,
            protocol: Protocol::Mi2s { mode, lines },
        })
    }
    /// Physical framing on each data line.
    pub const fn frame(&self) -> Frame {
        self.frame
    }
    /// Channel count, sample rate and significant bits.
    pub const fn media(&self) -> afe::Media {
        self.media
    }
    /// MI2S serial data pins. TDM uses an external lane assignment.
    pub const fn lines(&self) -> Option<u8> {
        match self.protocol {
            Protocol::Mi2s { lines, .. } => Some(lines),
            Protocol::Tdm { .. } => None,
        }
    }
    /// Clock vote for the host-selected internal or external bit clock ID.
    /// The host holds this vote across configuration, start and stop.
    pub fn clock(&self, id: u32) -> afe::Clock {
        let mut clock = afe::Clock::internal(id, self.frame.bclk());
        if self.frame.timing().invert_bit {
            clock.attribute = afe::Attribute::Inverted;
        }
        clock
    }
    /// Slot use per physical data pin. MI2S reserves both wire positions
    /// even when the AFE client selects mono.
    pub const fn endpoint(&self, direction: Direction) -> Endpoint {
        let slots = self.mask as u64;
        let (tx, rx) = match direction {
            Direction::Playback => (slots, 0),
            Direction::Capture => (0, slots),
        };
        Endpoint {
            frame: self.frame,
            provider: self.provider,
            tx,
            rx,
            idle: Idle::Drive,
        }
    }
    /// Combine playback and capture for a pair of lines with common clocks.
    /// Supply the associated pair of MI2S pins when checking a multi-pin bus.
    pub fn duplex(&self, capture: &Self) -> Result<Endpoint> {
        if self.frame != capture.frame || self.provider != capture.provider {
            return Err(ENDPOINT);
        }
        Ok(Endpoint {
            rx: u64::from(capture.mask),
            ..self.endpoint(Direction::Playback)
        })
    }
    /// Physical port configuration. Supply the chosen port and negotiated
    /// AVS parameter layout. Use [`Self::mapping`] after configuring TDM.
    pub fn config(&self, port: afe::Port, layout: Layout) -> Result<afe::Config<'static>> {
        let interface = match self.protocol {
            Protocol::Mi2s { mode, .. } => afe::Interface::I2s(mode, self.provider),
            Protocol::Tdm { sync, drive, .. } => {
                let timing = self.frame.timing();
                afe::Interface::Tdm(afe::Tdm {
                    sync,
                    internal: self.provider,
                    slots: u16::from(self.frame.slots()),
                    drive,
                    invert: timing.invert_frame,
                    delay: u16::from(timing.delay),
                    width: u16::from(self.frame.width()),
                    mask: self.mask,
                })
            }
        };
        if interface.kind() != port.kind() {
            return Err(ENDPOINT);
        }
        Ok(afe::Config::linux(port, layout, self.media, interface))
    }
    /// Select the v2 (32 channel) offset table on AFE API 3 or later.
    /// Legacy firmware supports eight channels. MI2S needs no separate map.
    pub fn mapping(&self, afe_api: u32) -> Result<Option<afe::SlotMap<'_>>> {
        let Protocol::Tdm {
            ref offsets, lsb, ..
        } = self.protocol
        else {
            return Ok(None);
        };
        let extended = afe_api >= 3;
        if !extended && self.media.channels > 8 {
            return Err(SLOT);
        }
        Ok(Some(afe::SlotMap {
            extended,
            bits: self.media.bits,
            lsb,
            offsets: &offsets[..usize::from(self.media.channels)],
        }))
    }
}
