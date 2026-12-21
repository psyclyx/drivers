//! Single-destination DTMF control, as in q6afe.c afe_dtmf_generate_rx.
use super::{Kind, Port};
use crate::{Command, Direction, Encoded, Error, Reply, Result, Service, Tone, wire::Writer};
/// Generate or stop DTMF on the selected RX port.
pub const AFE_PORTS_CMD_DTMF_CTL: u32 = 0x0001_0102;
/// One downstream DTMF generator request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pulse {
    /// Valid keypad pair.
    pub tone: Tone,
    /// Milliseconds (1 to 65534) or `u16::MAX` for a continuous tone.
    pub duration: u16,
    /// Firmware volume.
    pub gain: u16,
}

/// AFE tone generator control for one playback interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dtmf {
    /// Physical RX port.
    pub port: Port,
    /// Start or replace the tone, or pass `None` to disable it.
    pub pulse: Option<Pulse>,
}

impl Command for Dtmf {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if self.port.direction() != Direction::Playback || self.port.kind() == Kind::Pseudo {
            return Err(Error::Port);
        }
        let mut w = Writer::new(dst);
        if let Some(p) = self.pulse {
            if p.duration == 0 || p.tone.symbol().is_none() {
                return Err(Error::Field);
            }
            w.u64(if p.duration == u16::MAX {
                u64::MAX
            } else {
                u64::from(p.duration)
            })?;
            w.u16(p.tone.high)?;
            w.u16(p.tone.low)?;
            w.u16(p.gain)?;
        } else {
            w.zero(14)?;
        }
        w.u16(1)?;
        w.u16(self.port.id())?;
        w.u16(0)?;
        Ok(Encoded::new(
            Service::Afe,
            AFE_PORTS_CMD_DTMF_CTL,
            Reply::Basic,
            w.len(),
        ))
    }
}
