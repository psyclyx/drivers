//! ASM hardware and software gain controls.
//! linux: q6asm_set_volume, q6asm_set_softvolume and q6asm_set_softpause.
use super::Stream;
use crate::{Command, Encoded, Error, Id, Layout, Result, Target, wire::Writer};
/// Gain ramp curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Curve {
    /// Linear.
    Linear = 0,
    /// Exponential.
    Exponential = 1,
    /// Logarithmic.
    Logarithmic = 2,
}

/// Software ramp parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ramp {
    /// Total duration in milliseconds.
    pub period_ms: u32,
    /// Step duration in microseconds.
    pub step_us: u32,
    /// Interpolation.
    pub curve: Curve,
}

impl Ramp {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.period_ms > 15_000 || self.step_us > 15_000_000 {
            return Err(Error::Field);
        }
        w.u32(self.period_ms)?;
        w.u32(self.step_us)?;
        w.u32(self.curve as u32)
    }
}
/// Volume or mute parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gain<'a> {
    /// Q13 gain.
    Master(u16),
    /// Left and right Q13 gains.
    Stereo(u16, u16),
    /// Mute or unmute.
    Mute(bool),
    /// Software volume ramp.
    Soft(Ramp),
    /// Software pause ramp.
    SoftPause(bool, Ramp),
    /// AVS channel positions and Q28 gains.
    Channels(&'a [(u8, u32)]),
    /// AVS channel positions and mute flags.
    Muted(&'a [(u8, bool)]),
}

fn pairs<T: Copy + Into<u32>>(w: &mut Writer<'_>, values: &[(u8, T)]) -> Result<()> {
    if !(1..=8).contains(&values.len()) {
        return Err(Error::Channel);
    }
    w.u32(values.len() as u32)?;
    let mut used = 0u64;
    for &(id, value) in values {
        if !(1..=63).contains(&id) || used & (1 << id) != 0 {
            return Err(Error::Channel);
        }
        used |= 1 << id;
        w.u32(u32::from(id))?;
        w.u32(value.into())?;
    }
    w.zero(8 * (8 - values.len()))
}
/// Set one volume control parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Volume<'a> {
    /// Session and stream.
    pub stream: Stream,
    /// AVS parameter header layout.
    pub layout: Layout,
    /// Address the second volume module.
    pub secondary: bool,
    /// Parameter and value.
    pub gain: Gain<'a>,
}

impl Command for Volume<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let module = if self.secondary {
            0x0001_0910
        } else {
            0x0001_0bfe
        };
        let parameter = match self.gain {
            Gain::Master(_) => 0x0001_0bff,
            Gain::Stereo(..) => 0x0001_0c00,
            Gain::Mute(_) => 0x0001_0c01,
            Gain::Soft(_) => 0x0001_0c29,
            Gain::SoftPause(..) => 0x0001_0d6a,
            Gain::Channels(_) => 0x0001_0713,
            Gain::Muted(_) => 0x0001_0714,
        };
        Target::Stream(self.stream).one(
            self.layout,
            dst,
            Id::new(module, parameter),
            |w| match self.gain {
                Gain::Master(gain) => w.u32(u32::from(gain)),
                Gain::Stereo(l, r) => {
                    w.u16(l)?;
                    w.u16(r)
                }
                Gain::Mute(mute) => w.u32(u32::from(mute)),
                Gain::Soft(ramp) => ramp.write(w),
                Gain::SoftPause(enabled, ramp) => {
                    w.u32(u32::from(enabled))?;
                    ramp.write(w)
                }
                Gain::Channels(channels) => pairs(w, channels),
                Gain::Muted(muted) => pairs(w, muted),
            },
        )
    }
}
