//! Channel policy, request correlation and event decoding.
use crate::{
    Error, Fault, Result,
    error::{envelope, payload},
};
use audioreach::{Reply, apm, data};
use gpr::{Class, Header, Packet, domain};
use hw::{
    Bound,
    time::{ms, us},
};
/// Command and readiness wait policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Waiting for transport space.
    pub send: Bound,
    /// Graph and memory commands.
    pub reply: Bound,
    /// Individual readiness query.
    pub state: Bound,
    /// Readiness of the process manager after boot.
    pub ready: Bound,
    /// Resource vote.
    pub vote: Bound,
    /// Rendering through the end of stream.
    pub render: Bound,
    /// Shared ring position snapshot.
    pub position: Bound,
}
impl Timeouts {
    /// Mainline waits 5 s for a graph command (audioreach.c), as the
    /// vendor does for the close of all graphs. The vendor waits 1 s for
    /// a readiness answer and repeats after 50 ms for up to 300 s
    /// (spf-core.c), and 200 ms for a vote (audio_prm.c). Send, render
    /// and position budgets are driver policy.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(1000), us(100)),
        reply: Bound::new(ms(5000), us(100)),
        state: Bound::new(ms(1000), us(100)),
        ready: Bound::new(ms(300_000), ms(50)),
        vote: Bound::new(ms(200), us(100)),
        render: Bound::new(ms(5000), us(100)),
        position: Bound::new(ms(20), us(50)),
    };
}
/// Client configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Wait policy.
    pub timeouts: Timeouts,
    /// Maximum datagrams to process between sleeps.
    pub batch: u16,
}
impl Config {
    /// Linux waits.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        batch: 32,
    };
}
/// Identity of one published request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    /// Controller generation.
    pub generation: u64,
    /// Original command.
    pub header: Header,
    /// Required response.
    pub reply: Reply,
}
/// Unsolicited event or asynchronous completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Payload {
    /// Buffer handback or rendered end of stream.
    Data(data::Notice),
    /// Rejected data command and its status.
    Rejected(u32, u32),
    /// Subscribed module event and the first word of its payload.
    Event(u32, Option<u32>),
}
/// Decoded asynchronous message with its original routing fields. The
/// source port is the module instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    /// Controller generation.
    pub generation: u64,
    /// GPR event or response.
    pub header: Header,
    /// Decoded body.
    pub payload: Payload,
}
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Disposition {
    Skip,
    Accepted,
    Complete,
    Reject(u32),
    Notify(Payload),
}
pub(crate) fn word(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(*b.get(at..)?.first_chunk()?))
}
pub(crate) fn classify(packet: &Packet<'_>, pending: Option<Ticket>) -> Result<Disposition> {
    let r = packet.header;
    if r.source.domain != domain::ADSP || r.destination.domain != domain::APPS {
        return Ok(Disposition::Skip);
    }
    if let Some(ticket) = pending
        && let Some(reply) = packet.reply_to(ticket.header).map_err(envelope)?
    {
        return Ok(match reply {
            gpr::Reply::Result(0) if ticket.reply == Reply::Basic => Disposition::Complete,
            gpr::Reply::Result(0) | gpr::Reply::Accepted => Disposition::Accepted,
            gpr::Reply::Result(code) => Disposition::Reject(code),
            gpr::Reply::Specific { opcode, .. } if ticket.reply == Reply::Specific(opcode) => {
                Disposition::Complete
            }
            gpr::Reply::Specific { .. } => Disposition::Skip,
        });
    }
    if r.opcode == apm::APM_EVENT_MODULE_TO_CLIENT {
        let event = apm::Event::parse(packet.payload).map_err(payload)?;
        return Ok(Disposition::Notify(Payload::Event(
            event.id,
            word(event.payload, 0),
        )));
    }
    if r.opcode == gpr::BASIC_RSP_RESULT {
        let (Some(op), Some(code)) = (word(packet.payload, 0), word(packet.payload, 4)) else {
            return Err(Error::Device(Fault::Length));
        };
        // A late answer to an abandoned command has no owner.
        return Ok(if Class::of(op) == Some(Class::Data) && code != 0 {
            Disposition::Notify(Payload::Rejected(op, code))
        } else {
            Disposition::Skip
        });
    }
    Ok(data::Notice::parse(r.opcode, packet.payload)
        .map_err(payload)?
        .map_or(Disposition::Skip, |n| Disposition::Notify(Payload::Data(n))))
}
