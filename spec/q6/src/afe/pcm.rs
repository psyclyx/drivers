//! LPASS auxiliary PCM interfaces and shared bit clock IDs.
//! linux: apr_audio-v2.h and msm-dai-q6-v2.c
//! msm_dai_q6_max_num_slot, msm_dai_q6_auxpcm_hw_params and
//! msm_dai_q6_auxpcm_prepare.
use super::{Data, Kind, Media, Pcm, Port};
use crate::{Direction, Error, Result};

/// Auxiliary PCM blocks. Each shares the bit clock ID of its TDM block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Aux {
    /// First PCM interface.
    Primary = 0x100a,
    /// Second PCM interface.
    Secondary = 0x100c,
    /// Third PCM interface.
    Tertiary = 0x1012,
    /// Fourth PCM interface.
    Quaternary = 0x1014,
    /// Fifth PCM interface.
    Quinary = 0x103c,
    /// Sixth PCM interface.
    Senary = 0x103e,
}

impl Aux {
    /// Physical AFE port for either direction.
    pub const fn port(self, direction: Direction) -> Port {
        let offset = match direction {
            Direction::Playback => 0,
            Direction::Capture => 1,
        };
        Port {
            id: self as u16 + offset,
            kind: Kind::Aux,
        }
    }
    /// Service ID for an internal or external bit clock.
    pub const fn clock_id(self, external: bool) -> u32 {
        let block = match self {
            Self::Primary => 0,
            Self::Secondary => 1,
            Self::Tertiary => 2,
            Self::Quaternary => 3,
            Self::Quinary => 4,
            Self::Senary => 5,
        };
        shared_clock(block, external)
    }
}
const fn shared_clock(block: u32, external: bool) -> u32 {
    // Clock 0x20a is reserved for the fifth block's oversampling clock.
    0x200 + 2 * block + (block >= 5) as u32 + external as u32
}
impl Port {
    /// Auxiliary PCM block owning this port, if any.
    pub const fn aux(self) -> Option<Aux> {
        match self.id() & !1 {
            0x100a => Some(Aux::Primary),
            0x100c => Some(Aux::Secondary),
            0x1012 => Some(Aux::Tertiary),
            0x1014 => Some(Aux::Quaternary),
            0x103c => Some(Aux::Quinary),
            0x103e => Some(Aux::Senary),
            _ => None,
        }
    }
    /// LPASS bit clock ID of a serial PCM, TDM or MI2S port.
    /// Internal MI2S links support only the internal clock.
    pub const fn serial_clock(self, external: bool) -> Option<u32> {
        let n = self.id() as u32;
        let offset = external as u32;
        if let Some(aux) = self.aux() {
            return Some(aux.clock_id(external));
        }
        match n {
            0x1000..=0x1007 => Some(0x100 + ((n - 0x1000) & !1) + offset),
            0x1010 => Some(0x102 + offset),
            0x1016..=0x1019 => Some(0x10b + ((n - 0x1016) & !1) + offset),
            0x102e..=0x103b if !external => Some(0x10f + (n - 0x102e) / 2),
            0x9000..=0x909f => Some(shared_clock((n - 0x9000) / 16, external)),
            _ => None,
        }
    }
}

impl Pcm {
    /// Bits carried during one PCM frame, including idle slots.
    pub const fn frame_bits(self) -> Result<u16> {
        if self.frame > 5 {
            return Err(Error::Field);
        }
        Ok(8 << self.frame)
    }

    /// Check the v1 PCM parameter and return a mask of active wire slot
    /// numbers. The first slot occupies bit zero. A-law and µ-law may
    /// occupy eight-bit wire slots on peers supporting companded mode.
    pub fn check(self, m: Media) -> Result<u32> {
        if !matches!(m.rate, 8_000 | 16_000)
            || m.bits != 16
            || m.data != Data::Pcm
            || self.quantization > 5
        {
            return Err(Error::Format);
        }
        let active = usize::from(m.channels);
        if !(1..=4).contains(&active) || self.slots[active..].iter().any(|&v| v != 0) {
            return Err(Error::Channel);
        }
        let frame = self.frame_bits()?;
        if frame < m.channels * if self.quantization < 2 { 8 } else { 16 } {
            return Err(Error::Format);
        }
        let mut mask = 0;
        for &slot in &self.slots[..active] {
            if slot == 0 || slot > frame / 8 {
                return Err(Error::Channel);
            }
            let bit = 1 << (slot - 1);
            if mask & bit != 0 {
                return Err(Error::Channel);
            }
            mask |= bit;
        }
        Ok(mask)
    }

    /// Downstream mono DAI. Each active slot occupies sixteen clocks
    /// irrespective of quantization.
    pub fn linux(self, rate: u32) -> Result<Media> {
        let media = Media {
            rate,
            bits: 16,
            channels: 1,
            data: Data::Pcm,
        };
        self.check(media)?;
        if self.slots[0] > self.frame_bits()? / 16 {
            return Err(Error::Channel);
        }
        Ok(media)
    }
}

#[cfg(kani)]
#[kani::proof]
fn serial_banks() {
    let id: u16 = kani::any();
    if let Ok(port) = Port::new(id) {
        let external: bool = kani::any();
        let clock = port.serial_clock(external);
        if let Some(aux) = port.aux() {
            assert_eq!(aux.port(port.direction()), port);
            assert_eq!(clock, Some(aux.clock_id(external)));
        } else {
            assert_ne!(port.kind(), Kind::Aux);
        }
        if let Some(c) = clock {
            assert!((0x100..=0x115).contains(&c) || (0x200..=0x214).contains(&c));
            assert_ne!(c, 0x20a);
        }
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn slot_mask() {
    let p = Pcm {
        aux: false,
        internal: true,
        frame: kani::any(),
        quantization: kani::any(),
        drive: false,
        slots: kani::any(),
    };
    let n: u16 = kani::any();
    let media = Media {
        rate: 8000,
        bits: 16,
        channels: n,
        data: Data::Pcm,
    };
    if let Ok(mask) = p.check(media) {
        assert_eq!(mask.count_ones(), u32::from(n));
        assert!(n <= 4 && n >= 1);
        for i in 0..4 {
            let slot = p.slots[i];
            if i < usize::from(n) {
                assert!((1..=32).contains(&slot));
                assert_ne!(mask & (1 << (slot - 1)), 0);
            } else {
                assert_eq!(slot, 0);
            }
        }
    }
}
