//! Matrix gain and mute payloads.
//! linux: apr_audio-v2.h adm_cmd_matrix_ramp_gains_v5/v7,
//! adm_session_copp_gain_v5/v7 and adm_cmd_matrix_mute_v5/v7.
use super::{Copp, Matrix};
use crate::{
    Command, Encoded, Error, Reply, Result, Service,
    wire::{Writer, length16},
};
fn matrix(w: &mut Writer<'_>, m: Matrix) -> Result<()> {
    if !matches!(m, Matrix::Rx | Matrix::Tx) {
        return Err(Error::Port);
    }
    w.u32(m as u32)
}
fn route(
    w: &mut Writer<'_>,
    session: u16,
    device: Option<Copp>,
    n: usize,
    extended: bool,
) -> Result<()> {
    if !(1..=15).contains(&session) {
        return Err(Error::Port);
    }
    if n == 0 || n > if extended { 32 } else { 8 } {
        return Err(Error::Channel);
    }
    w.u16(session)?;
    w.u16(device.map_or(u16::MAX, Copp::id))
}
/// Gain targets for a session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gain<'a> {
    /// ASM session.
    pub session: u16,
    /// Single COPP or all connected COPPs.
    pub device: Option<Copp>,
    /// Ramp time in milliseconds.
    pub duration_ms: u16,
    /// Step time in milliseconds.
    pub step_ms: u16,
    /// Ordered Q13 target gains.
    pub channels: &'a [u16],
}

/// Apply a set of linear gain ramps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ramps<'a> {
    /// Playback or capture matrix.
    pub matrix: Matrix,
    /// Use v7 records with explicit channel count.
    pub extended: bool,
    /// Gain ramp per session or connection.
    pub gains: &'a [Gain<'a>],
}

impl Command for Ramps<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        matrix(&mut w, self.matrix)?;
        if self.gains.is_empty() {
            return Err(Error::Length);
        }
        w.u16(length16(self.gains.len())?)?;
        w.u16(0)?;
        for g in self.gains {
            route(&mut w, g.session, g.device, g.channels.len(), self.extended)?;
            w.u16(g.duration_ms)?;
            w.u16(g.step_ms)?;
            w.u16(0)?;
            if self.extended {
                w.u16(1)?;
                w.u16(length16(g.channels.len())?)?;
            }
            w.u16(0)?;
            for &value in g.channels {
                w.u16(value)?;
            }
            if self.extended {
                w.pad()?;
            } else {
                w.zero(16 - 2 * g.channels.len())?;
            }
        }
        let op = if self.extended {
            0x0001_036c
        } else {
            0x0001_032c
        };
        Ok(Encoded::new(Service::Adm, op, Reply::Basic, w.len()))
    }
}
/// Apply an immediate or ramped matrix mute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mute<'a> {
    /// Playback or capture matrix.
    pub matrix: Matrix,
    /// Use v7 records with explicit channel count.
    pub extended: bool,
    /// ASM session.
    pub session: u16,
    /// Single COPP or all connected COPPs.
    pub device: Option<Copp>,
    /// Ramp time.
    pub duration_ms: u16,
    /// Ordered mute flags.
    pub channels: &'a [bool],
}

impl Command for Mute<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        matrix(&mut w, self.matrix)?;
        route(
            &mut w,
            self.session,
            self.device,
            self.channels.len(),
            self.extended,
        )?;
        if self.extended {
            w.u16(self.duration_ms)?;
            w.u16(1)?;
            w.u16(length16(self.channels.len())?)?;
        }
        for &flag in self.channels {
            w.bytes(&[u8::from(flag)])?;
        }
        if self.extended {
            w.pad()?;
        } else {
            w.zero(8 - self.channels.len())?;
            w.u16(self.duration_ms)?;
            w.u16(0)?;
        }
        let op = if self.extended {
            0x0001_036d
        } else {
            0x0001_032d
        };
        Ok(Encoded::new(Service::Adm, op, Reply::Basic, w.len()))
    }
}
