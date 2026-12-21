//! Data Flow Control v01. The QMI form carries nested QoS identifiers
//! per bearer. Optional receive-byte counts belong to the MAP command
//! variant. linux: techpack/datarmnet/core/dfc_qmi.c and dfc_defs.h.
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status,
    data::Endpoint,
    packed::{Array, Element, Reader, Record, Sequence, Writer},
    service::{self, flag},
};
/// Data Flow Control service.
pub const SERVICE: u32 = 0x4e;
/// Major version.
pub const VERSION: u8 = 1;
/// Register asynchronous flow and link updates.
pub const REGISTER: u16 = 1;
/// Bind a client to a physical data interface.
pub const BIND: u16 = 0x20;
/// Grant update indication.
pub const FLOW: u16 = 0x22;
/// Read current grant sizes.
pub const QUERY: u16 = 0x23;
/// Transmit link status indication.
pub const LINK: u16 = 0x24;
/// Number of bearers in a status message.
pub const MAX: u16 = 16;
/// Number of QoS identifiers per bearer.
pub const QOS: u16 = 2;
/// TCP acknowledgements can use a separate queue.
pub const BIDIRECTIONAL: u32 = 1;
/// The modem is changing the radio access technology.
pub const SWITCH: u32 = 2;
/// Bearer wildcard.
pub const ALL: u8 = u8::MAX;
/// Optional event subscriptions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registration {
    /// Report flow status.
    pub flow: Option<bool>,
    /// Report transmit link changes.
    pub link: Option<bool>,
}

/// Service request.
#[derive(Clone, Copy, Debug)]
pub enum Request<'a> {
    /// Configure event delivery.
    Register(Registration),
    /// Associate this client with a data endpoint.
    Bind(Option<Endpoint>),
    /// Query the listed bearers or omit the list to query all.
    Query(Option<&'a [u8]>),
}
impl<'a> Request<'a> {
    /// Service-local message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Bind(_) => BIND,
            Self::Register(_) => REGISTER,
            Self::Query(_) => QUERY,
        }
    }
    /// Encode a request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Register(v) => {
                if let Some(value) = v.flow {
                    w.u8(0x10, u8::from(value))?;
                }
                if let Some(value) = v.link {
                    w.u8(0x11, u8::from(value))?;
                }
            }
            Self::Bind(Some(ep)) => w.bytes(0x10, &ep.bytes())?,
            Self::Query(Some(b)) => Array::<u8, 1>::new(b).write(&mut w, 0x10, MAX)?,
            Self::Bind(None) | Self::Query(None) => {}
        }
        Ok(w.finish()?)
    }
    /// Read client requests.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        Ok(match msg.header.id {
            REGISTER => {
                msg.validate(&[], &[0x10, 0x11])?;
                Self::Register(Registration {
                    flow: flag(msg, 0x10)?,
                    link: flag(msg, 0x11)?,
                })
            }
            BIND => {
                msg.validate(&[], &[0x10])?;
                Self::Bind(Endpoint::optional(msg, 0x10)?)
            }
            QUERY => {
                msg.validate(&[], &[0x10])?;
                Self::Query(
                    msg.get(0x10)?
                        .map(|b| service::counted(b, 0x10, MAX as u8, 1))
                        .transpose()?,
                )
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
/// Subscription, virtual interface and bearer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bearer {
    /// Subscription ID.
    pub subscription: u8,
    /// MAP multiplexing ID.
    pub mux: u8,
    /// Bearer number or [`ALL`].
    pub id: u8,
}

impl Bearer {
    fn read(r: &mut Reader<'_>) -> ServiceResult<Self> {
        Ok(Self {
            subscription: r.u8()?,
            mux: r.u8()?,
            id: r.u8()?,
        })
    }
    fn bytes(self) -> [u8; 3] {
        [self.subscription, self.mux, self.id]
    }
}
/// Quality-of-service flow.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Qos {
    /// IP flow identifier.
    pub id: u32,
    /// IP version, typically four or six.
    pub family: u32,
}

impl Element<'_> for Qos {
    fn read(r: &mut Reader<'_>) -> ServiceResult<Self> {
        Ok(Self {
            id: r.u32()?,
            family: r.u32()?,
        })
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.u32(self.id)?;
        w.u32(self.family)
    }
}
/// One grant and its optional QoS flows.
#[derive(Clone, Copy, Debug)]
pub struct Grant<'a> {
    /// Addressed bearer.
    pub bearer: Bearer,
    /// Current grant.
    pub bytes: u32,
    /// Modem sequence.
    pub sequence: u16,
    /// Associated flows.
    pub qos: Sequence<'a, Qos>,
}

impl<'a> Element<'a> for Grant<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Ok(Self {
            bearer: Bearer::read(r)?,
            bytes: r.u32()?,
            sequence: r.u16()?,
            qos: Sequence::take(r, QOS)?,
        })
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.bytes(&self.bearer.bytes())?;
        w.u32(self.bytes)?;
        w.u16(self.sequence)?;
        self.qos.put(w, QOS)
    }
}
/// Grant list in a query response or flow indication.
pub type Grants<'a> = Sequence<'a, Grant<'a>>;
/// Encode a current-status response.
pub fn reply(
    dst: &mut [u8],
    req: Header,
    status: Status,
    grants: Option<Grants<'_>>,
) -> ServiceResult<usize> {
    let mut w = service::response(dst, req, QUERY, status)?;
    if let Some(g) = grants {
        g.write(&mut w, 0x10, MAX)?;
    }
    Ok(w.finish()?)
}
/// Read a current-status response after transaction matching.
pub fn grants(msg: Message<'_>) -> ServiceResult<(Status, Option<Grants<'_>>)> {
    service::expect(msg, Kind::Response, QUERY)?;
    msg.validate(&[RESPONSE], &[0x10])?;
    Ok((msg.status()?, Sequence::optional(msg, 0x10, MAX)?))
}
/// Ancillary flags supplied with grants.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ancillary {
    /// Addressed bearer.
    pub bearer: Bearer,
    /// Mask including [`SWITCH`] and [`BIDIRECTIONAL`].
    pub flags: u32,
}
impl Record<7> for Ancillary {
    fn read(b: &[u8; 7], tag: u8) -> ServiceResult<Self> {
        let mut r = Reader::new(b, tag);
        Ok(Self {
            bearer: Bearer::read(&mut r)?,
            flags: r.u32()?,
        })
    }
    fn write(&self, b: &mut [u8; 7], _: u8) -> ServiceResult<()> {
        b[..3].copy_from_slice(&self.bearer.bytes());
        b[3..].copy_from_slice(&self.flags.to_le_bytes());
        Ok(())
    }
}

/// Bearer and address family for transmit link changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Family {
    /// Addressed bearer.
    pub bearer: Bearer,
    /// IP version.
    pub family: u32,
}
impl Record<7> for Family {
    fn read(b: &[u8; 7], tag: u8) -> ServiceResult<Self> {
        let mut r = Reader::new(b, tag);
        Ok(Self {
            bearer: Bearer::read(&mut r)?,
            family: r.u32()?,
        })
    }
    fn write(&self, b: &mut [u8; 7], _: u8) -> ServiceResult<()> {
        b[..3].copy_from_slice(&self.bearer.bytes());
        b[3..].copy_from_slice(&self.family.to_le_bytes());
        Ok(())
    }
}

/// Grant update indication.
#[derive(Clone, Copy, Debug, Default)]
pub struct Flow<'a> {
    /// New grant sizes.
    pub grants: Option<Grants<'a>>,
    /// End-of-data acknowledgement requested.
    pub ack: Option<bool>,
    /// Per-bearer flags.
    pub ancillary: Option<Array<'a, Ancillary, 7>>,
}

impl Flow<'_> {
    /// Find the first flag mask for a bearer.
    pub fn flags(self, b: Bearer) -> u32 {
        self.ancillary
            .and_then(|list| list.iter().find(|item| item.bearer == b))
            .map_or(0, |item| item.flags)
    }
}
/// Transmit link status indication.
#[derive(Clone, Copy, Debug)]
pub struct Link<'a> {
    /// Transmit enabled.
    pub up: bool,
    /// Affected bearers.
    pub bearers: Option<Array<'a, Family, 7>>,
}

/// Unsolicited update.
#[derive(Clone, Copy, Debug)]
pub enum Indication<'a> {
    /// Flow control grants.
    Flow(Flow<'a>),
    /// Transmit status.
    Link(Link<'a>),
}
impl<'a> Indication<'a> {
    /// Encode one indication.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let id = match self {
            Self::Flow(_) => FLOW,
            Self::Link(_) => LINK,
        };
        let mut w = Builder::new(
            dst,
            Header {
                transaction,
                ..Header::indication(id)
            },
        )?;
        match self {
            Self::Flow(f) => {
                if let Some(grants) = f.grants {
                    grants.write(&mut w, 0x10, MAX)?;
                }
                if let Some(v) = f.ack {
                    w.u8(0x11, u8::from(v))?;
                }
                if let Some(a) = f.ancillary {
                    a.write(&mut w, 0x12, MAX)?;
                }
            }
            Self::Link(l) => {
                w.u8(1, u8::from(l.up))?;
                if let Some(b) = l.bearers {
                    b.write(&mut w, 0x10, MAX)?;
                }
            }
        }
        Ok(w.finish()?)
    }
    /// Decode one indication, checking every nested count before returning.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, msg.header.id)?;
        Ok(match msg.header.id {
            FLOW => {
                msg.validate(&[], &[0x10, 0x11, 0x12])?;
                Self::Flow(Flow {
                    grants: Sequence::optional(msg, 0x10, MAX)?,
                    ack: flag(msg, 0x11)?,
                    ancillary: Array::optional(msg, 0x12, MAX)?,
                })
            }
            LINK => {
                msg.validate(&[1], &[0x10])?;
                Self::Link(Link {
                    up: service::boolean(msg.u8(1)?, 1)?,
                    bearers: Array::optional(msg, 0x10, MAX)?,
                })
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
