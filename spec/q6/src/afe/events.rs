//! AFE module events on the shared audio channel.
//! linux: afe_spdif_reg_event_cfg, afe_spkr_prot_reg_event_cfg and
//! afe_callback in q6afe.c.
use super::{Kind, Port, spdif};
use crate::{
    Command, Direction, Encoded, Error, Id, Reply, Result, Service,
    wire::{Writer, get32},
};

/// Change module event registration.
pub const AFE_PORT_CMD_MOD_EVENT_CFG: u32 = 0x0001_00fd;
/// Asynchronous AFE event.
pub const AFE_PORT_MOD_EVENT: u32 = 0x0001_010c;
const FORMAT: Id = Id::new(0x0001_0251, 0x0001_010e);
const DC_V2: Id = Id::new(0x0001_026f, 0x0001_010d);
const DC_V4: Id = Id::new(0x0001_02d3, 0x0001_010d);

/// Recognized module registrations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventKind {
    /// Receiver state, rate and IEC 60958 bytes.
    Spdif,
    /// Speaker protection v2 VI DC detection.
    SpeakerV2,
    /// Speaker protection v4 VI DC detection.
    SpeakerV4,
}

impl EventKind {
    /// Select speaker event layout for an AFE service version.
    pub const fn speaker(afe_api: u32) -> Self {
        if afe_api >= 9 {
            Self::SpeakerV4
        } else {
            Self::SpeakerV2
        }
    }
    /// Module and event ID in the registration and callback.
    pub const fn id(self) -> Id {
        match self {
            Self::Spdif => FORMAT,
            Self::SpeakerV2 => DC_V2,
            Self::SpeakerV4 => DC_V4,
        }
    }
    /// Verify the source of the DSP event.
    pub fn check(self, port: Port) -> Result<()> {
        if port.direction() != Direction::Capture
            || (port.kind() == Kind::Spdif) != (self == Self::Spdif)
        {
            return Err(Error::Port);
        }
        Ok(())
    }
}
/// Register or remove one event on one AFE port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Subscription {
    /// Physical source.
    pub port: Port,
    /// Event identifier.
    pub kind: EventKind,
    /// Register when true.
    pub enable: bool,
}

impl Command for Subscription {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        self.kind.check(self.port)?;
        let id = self.kind.id();
        let mut w = Writer::new(dst);
        w.u32(1)?;
        w.u32(u32::from(self.port.id()))?;
        w.u32(1)?;
        w.u32(id.module)?;
        w.u32(u32::from(id.instance))?;
        w.u32(id.parameter)?;
        w.u32(u32::from(self.enable))?;
        let route = u16::from(self.kind == EventKind::Spdif);
        Ok(Encoded::new(
            Service::Afe,
            AFE_PORT_CMD_MOD_EVENT_CFG,
            Reply::Basic,
            w.len(),
        )
        .ports(route, route))
    }
}

/// Decoded event payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Report {
    /// Detected S/PDIF input.
    Spdif(spdif::Signal),
    /// DC detection with one bit per active channel.
    Dc {
        /// Number of channels reported.
        channels: u8,
        /// Bit i indicates a DC fault on channel i.
        mask: u8,
    },
}

/// One decoded event, including its source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModuleEvent {
    /// Physical source.
    pub port: Port,
    /// Exact subscribed event.
    pub kind: EventKind,
    /// Hardware report.
    pub report: Report,
}

fn detection(b: &[u8], n: u32) -> Result<Report> {
    if !(1..=4).contains(&n) || b.len() != n as usize * 4 {
        return Err(Error::Length);
    }
    let mut mask = 0;
    for i in 0..n {
        match get32(b, i as usize * 4)? {
            0 => (),
            1 => mask |= 1 << i,
            _ => return Err(Error::Field),
        }
    }
    Ok(Report::Dc {
        channels: n as u8,
        mask,
    })
}
impl ModuleEvent {
    /// Decode the 24-byte event header and its declared payload. Unknown
    /// module/event pairs return [`Error::Opcode`] for another client.
    pub fn parse(b: &[u8]) -> Result<Self> {
        let kind = match Id::new(get32(b, 8)?, get32(b, 16)?) {
            FORMAT => EventKind::Spdif,
            DC_V2 => EventKind::SpeakerV2,
            DC_V4 => EventKind::SpeakerV4,
            _ => return Err(Error::Opcode),
        };
        if get32(b, 0)? > 1 {
            return Err(Error::Version);
        }
        if get32(b, 12)? != 0 {
            return Err(Error::Field);
        }
        let size = get32(b, 20)? as usize;
        if b.len().saturating_sub(24) != size {
            return Err(Error::Length);
        }
        let port = Port::new(u16::try_from(get32(b, 4)?).map_err(|_| Error::Port)?)?;
        kind.check(port)?;
        let data = &b[24..];
        let report = match kind {
            EventKind::Spdif => Report::Spdif(spdif::Signal::parse(data)?),
            EventKind::SpeakerV2 => detection(data, 2)?,
            EventKind::SpeakerV4 => {
                let count = get32(data, 0)?;
                detection(&data[4..], count)?
            }
        };
        Ok(Self { port, kind, report })
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn detected_channels() {
    let n: u32 = kani::any();
    let b: [u8; 16] = kani::any();
    if let Ok(Report::Dc { channels, mask }) = detection(&b, n) {
        assert_eq!(channels, 4);
        for i in 0..4 {
            assert_eq!(get32(&b, 4 * i).unwrap(), u32::from((mask >> i) & 1));
        }
    }
}
