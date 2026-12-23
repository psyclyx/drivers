//! Channel policy, APR request correlation and event decoding.
use crate::{
    Error, Fault, Result,
    error::{envelope, payload},
};
use apr::{Header, Kind, Packet, domain, service};
use hw::{
    Bound,
    time::{ms, us},
};
use q6::{Layout, Reply, Service, afe, asm, avcs};
/// Command and readiness wait policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Waiting for transport space.
    pub send: Bound,
    /// Ordinary response.
    pub reply: Bound,
    /// Individual readiness query.
    pub state: Bound,
    /// Boot readiness.
    pub ready: Bound,
    /// Drain before rendered EOS.
    pub render: Bound,
    /// Shared ring position snapshot.
    pub position: Bound,
}

impl Timeouts {
    /// Linux uses 1 s for ordinary APR commands, 100 ms per AVCS
    /// readiness query and 3 s to load modules, polling every 50 ms.
    /// Poll the nonblocking transport at 100 µs. The position and
    /// playback drain budgets are driver policy.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(1000), us(100)),
        reply: Bound::new(ms(1000), us(100)),
        state: Bound::new(ms(100), us(100)),
        ready: Bound::new(ms(3000), ms(50)),
        render: Bound::new(ms(5000), us(100)),
        position: Bound::new(ms(20), us(50)),
    };
}
/// APR audio client configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Wait policy.
    pub timeouts: Timeouts,
    /// AVS module instance capability.
    pub layout: Layout,
    /// Specific ADSP state, or any nonzero state.
    pub ready_state: Option<u32>,
    /// Permit a peer without AVCS version discovery.
    pub legacy_fallback: bool,
    /// Maximum datagrams to process between sleeps.
    pub batch: u16,
}

impl Config {
    /// Downstream readiness and response policy. Select instance IDs
    /// explicitly when the machine's calibration format supports them.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        layout: Layout::Legacy,
        ready_state: None,
        legacy_fallback: true,
        batch: 32,
    };
}
/// Detected AVS firmware and service API levels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Firmware {
    /// ADSP build.
    pub build: avcs::Build,
    /// Audio core API.
    pub core: u32,
    /// Audio front end API.
    pub afe: u32,
    /// Audio device manager API.
    pub adm: u32,
    /// Audio stream manager API.
    pub asm: u32,
    /// Voice processor API, independent of the CVD interface revision.
    pub cvp: u32,
    /// Listen stream manager API.
    pub lsm: u32,
}

impl Firmware {
    /// Parse a firmware version payload. Missing APIs report zero.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let fw = avcs::Firmware::parse(bytes).map_err(payload)?;
        let version = |svc| fw.api(svc).map_or(0, |api| api.version);
        Ok(Self {
            build: fw.build,
            core: version(Service::Core),
            afe: version(Service::Afe),
            adm: version(Service::Adm),
            asm: version(Service::Asm),
            cvp: fw
                .services()
                .find(|api| api.id == u32::from(service::CVP))
                .map_or(0, |api| api.version),
            lsm: version(Service::Lsm),
        })
    }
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

/// Unsolicited notice or asynchronous completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Payload {
    /// Stream lifecycle, buffer or timing event.
    Stream(asm::Event),
    /// AFE module event from a speaker protection or S/PDIF port.
    Module(afe::ModuleEvent),
    /// AFE proxy watermark or state.
    Proxy(afe::ProxyStatus),
    /// AFE proxy data command and returned status, zero on success.
    ProxyDone(u32, u32),
    /// Original buffer opcode and ADSP rejection code.
    Rejected(u32, u32),
}

/// Decoded asynchronous event with its original routing fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    /// Controller generation.
    pub generation: u64,
    /// APR event or response.
    pub header: Header,
    /// Service-specific data.
    pub payload: Payload,
}

impl Notice {
    /// Stream addressed by this event, if any.
    pub fn stream(self) -> Option<asm::Stream> {
        (self.header.destination.service == service::ASM)
            .then(|| asm::Stream::from_port(self.header.destination.port).ok())
            .flatten()
    }
}
pub(crate) enum Disposition {
    Skip,
    Accepted,
    Complete,
    Reject(u32),
    Notify(Payload),
}
fn word(data: &[u8]) -> Result<u32> {
    let first = data
        .first_chunk::<4>()
        .ok_or(Error::Device(Fault::Length))?;
    Ok(u32::from_le_bytes(*first))
}
pub(crate) fn classify(packet: &Packet<'_>, pending: Option<Ticket>) -> Result<Disposition> {
    let r = packet.header;
    if r.source.domain != domain::ADSP
        || r.destination.domain != domain::APPS
        || !matches!(r.kind, Kind::Event | Kind::Response)
    {
        return Ok(Disposition::Skip);
    }
    if r.opcode == apr::RESET_EVENTS {
        return Err(Error::Device(Fault::Reset));
    }
    if r.source.service == service::AFE
        && r.destination.service == service::AFE
        && r.opcode == afe::AFE_PORT_MOD_EVENT
    {
        return match afe::ModuleEvent::parse(packet.payload) {
            Ok(event) => Ok(Disposition::Notify(Payload::Module(event))),
            Err(q6::Error::Opcode) => Ok(Disposition::Skip),
            Err(e) => Err(payload(e)),
        };
    }
    if let Some(ticket) = pending {
        let request = ticket.header;
        if let Some(reply) = packet.reply_to(request).map_err(envelope)? {
            return Ok(match reply {
                apr::Reply::Result(0) if ticket.reply == Reply::Basic => Disposition::Complete,
                apr::Reply::Result(0) | apr::Reply::Accepted => Disposition::Accepted,
                apr::Reply::Result(code) => Disposition::Reject(code),
                apr::Reply::Service { opcode, .. }
                    if ticket.reply == Reply::Service(opcode)
                        || ticket.reply == Reply::Event(opcode) =>
                {
                    Disposition::Complete
                }
                apr::Reply::Service { .. } => Disposition::Skip,
            });
        }
        if r.kind == Kind::Event
            && r.source == request.destination
            && r.destination == request.source
            && r.token == request.token
            && matches!(ticket.reply, Reply::Service(op) | Reply::Event(op) if op == r.opcode)
        {
            // Some firmware marks answers as events, and Linux ignores the kind.
            return Ok(Disposition::Complete);
        }
    }
    if r.source.service != r.destination.service {
        return Ok(Disposition::Skip);
    }
    if r.source.service == service::AFE && r.opcode == afe::AFE_EVENT_RT_PROXY_PORT_STATUS {
        return Ok(Disposition::Notify(Payload::Proxy(
            afe::ProxyStatus::parse(packet.payload).map_err(payload)?,
        )));
    }
    if r.source.service == service::AFE
        && r.kind == Kind::Response
        && r.opcode == apr::BASIC_RSP_RESULT
    {
        let op = word(packet.payload)?;
        if matches!(
            op,
            afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2
                | afe::AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2
        ) {
            if packet.payload.len() != 8 {
                return Err(Error::Device(Fault::Length));
            }
            return Ok(Disposition::Notify(Payload::ProxyDone(
                op,
                word(&packet.payload[4..])?,
            )));
        }
    }
    if r.source.service != service::ASM
        || r.source.port != r.destination.port
        || asm::Stream::from_port(r.destination.port).is_err()
    {
        return Ok(Disposition::Skip);
    }
    if r.opcode == apr::BASIC_RSP_RESULT && r.kind == Kind::Response {
        let op = word(packet.payload)?;
        if matches!(
            op,
            asm::ASM_DATA_CMD_WRITE_V2 | asm::ASM_DATA_CMD_READ_V2 | asm::ASM_DATA_CMD_EOS
        ) {
            if packet.payload.len() != 8 {
                return Err(Error::Device(Fault::Length));
            }
            let code = word(&packet.payload[4..])?;
            if code != 0 {
                return Ok(Disposition::Notify(Payload::Rejected(op, code)));
            }
        }
        return Ok(Disposition::Skip);
    }
    match asm::Event::parse(r.opcode, packet.payload) {
        Ok(e) => Ok(Disposition::Notify(Payload::Stream(e))),
        Err(q6::Error::Opcode) => Ok(Disposition::Skip),
        Err(e) => Err(payload(e)),
    }
}
