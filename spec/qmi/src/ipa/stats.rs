//! Embedded IPA data usage and statistics requests and replies.
use super::{APN, CLIENTS, ENABLE_CLIENTS, QUOTA, REACHED, STATS, STOP, put, word};
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status,
    packed::{Array, Record, Words},
    service,
};
/// Pipe statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pipe {
    /// Pipe ID.
    pub index: u32,
    /// IPv4 packets.
    pub ipv4_packets: u64,
    /// IPv4 bytes.
    pub ipv4_bytes: u64,
    /// IPv6 packets.
    pub ipv6_packets: u64,
    /// IPv6 bytes.
    pub ipv6_bytes: u64,
}
impl Record<36> for Pipe {
    fn read(b: &[u8; 36], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            index: word(b, 0),
            ipv4_packets: u64::from_le_bytes(
                b[4..12].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            ipv4_bytes: u64::from_le_bytes(
                b[12..20].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            ipv6_packets: u64::from_le_bytes(
                b[20..28].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            ipv6_bytes: u64::from_le_bytes(
                b[28..36].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
        })
    }
    fn write(&self, b: &mut [u8; 36], _: u8) -> ServiceResult<()> {
        put(b, 0, self.index);
        b[4..12].copy_from_slice(&self.ipv4_packets.to_le_bytes());
        b[12..20].copy_from_slice(&self.ipv4_bytes.to_le_bytes());
        b[20..28].copy_from_slice(&self.ipv6_packets.to_le_bytes());
        b[28..36].copy_from_slice(&self.ipv6_bytes.to_le_bytes());
        Ok(())
    }
}
/// A counted array of pipe statistics records.
pub type Pipes<'a> = Array<'a, Pipe, 36>;

/// Filter statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rule {
    /// Filter rule index.
    pub index: u32,
    /// Number of packets.
    pub packets: u64,
}
impl Record<12> for Rule {
    fn read(b: &[u8; 12], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            index: word(b, 0),
            packets: u64::from_le_bytes(b[4..12].try_into().map_err(|_| crate::Error::Width(tag))?),
        })
    }
    fn write(&self, b: &mut [u8; 12], _: u8) -> ServiceResult<()> {
        put(b, 0, self.index);
        b[4..12].copy_from_slice(&self.packets.to_le_bytes());
        Ok(())
    }
}
/// A counted array of filter statistics records.
pub type Rules<'a> = Array<'a, Rule, 12>;

/// Access point statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Network {
    /// Multiplexer ID.
    pub mux: u32,
    /// Uplink packets.
    pub uplink_packets: u64,
    /// Uplink bytes.
    pub uplink_bytes: u64,
    /// Downlink packets.
    pub downlink_packets: u64,
    /// Downlink bytes.
    pub downlink_bytes: u64,
}
impl Record<36> for Network {
    fn read(b: &[u8; 36], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            mux: word(b, 0),
            uplink_packets: u64::from_le_bytes(
                b[4..12].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            uplink_bytes: u64::from_le_bytes(
                b[12..20].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            downlink_packets: u64::from_le_bytes(
                b[20..28].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            downlink_bytes: u64::from_le_bytes(
                b[28..36].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
        })
    }
    fn write(&self, b: &mut [u8; 36], _: u8) -> ServiceResult<()> {
        put(b, 0, self.mux);
        b[4..12].copy_from_slice(&self.uplink_packets.to_le_bytes());
        b[12..20].copy_from_slice(&self.uplink_bytes.to_le_bytes());
        b[20..28].copy_from_slice(&self.downlink_packets.to_le_bytes());
        b[28..36].copy_from_slice(&self.downlink_bytes.to_le_bytes());
        Ok(())
    }
}
/// A counted array of access point statistics records.
pub type Networks<'a> = Array<'a, Network, 36>;

/// Usage quota.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Quota {
    /// Multiplexer ID.
    pub mux: u32,
    /// Megabyte limit.
    pub megabytes: u64,
}
impl Record<12> for Quota {
    fn read(b: &[u8; 12], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            mux: word(b, 0),
            megabytes: u64::from_le_bytes(
                b[4..12].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
        })
    }
    fn write(&self, b: &mut [u8; 12], _: u8) -> ServiceResult<()> {
        put(b, 0, self.mux);
        b[4..12].copy_from_slice(&self.megabytes.to_le_bytes());
        Ok(())
    }
}
/// A counted array of usage quota records.
pub type Quotas<'a> = Array<'a, Quota, 12>;

/// Client statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Client {
    /// Client identifier.
    pub id: u32,
    /// Source pipe.
    pub pipe: u32,
    /// Uplink IPv4 bytes.
    pub uplink_v4: u64,
    /// Uplink IPv6 bytes.
    pub uplink_v6: u64,
    /// Downlink IPv4 bytes.
    pub downlink_v4: u64,
    /// Downlink IPv6 bytes.
    pub downlink_v6: u64,
    /// Uplink IPv4 packets.
    pub uplink_v4_packets: u32,
    /// Uplink IPv6 packets.
    pub uplink_v6_packets: u32,
    /// Downlink IPv4 packets.
    pub downlink_v4_packets: u32,
    /// Downlink IPv6 packets.
    pub downlink_v6_packets: u32,
}
impl Record<56> for Client {
    fn read(b: &[u8; 56], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            id: word(b, 0),
            pipe: word(b, 4),
            uplink_v4: u64::from_le_bytes(
                b[8..16].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            uplink_v6: u64::from_le_bytes(
                b[16..24].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            downlink_v4: u64::from_le_bytes(
                b[24..32].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            downlink_v6: u64::from_le_bytes(
                b[32..40].try_into().map_err(|_| crate::Error::Width(tag))?,
            ),
            uplink_v4_packets: word(b, 40),
            uplink_v6_packets: word(b, 44),
            downlink_v4_packets: word(b, 48),
            downlink_v6_packets: word(b, 52),
        })
    }
    fn write(&self, b: &mut [u8; 56], _: u8) -> ServiceResult<()> {
        put(b, 0, self.id);
        put(b, 4, self.pipe);
        b[8..16].copy_from_slice(&self.uplink_v4.to_le_bytes());
        b[16..24].copy_from_slice(&self.uplink_v6.to_le_bytes());
        b[24..32].copy_from_slice(&self.downlink_v4.to_le_bytes());
        b[32..40].copy_from_slice(&self.downlink_v6.to_le_bytes());
        put(b, 40, self.uplink_v4_packets);
        put(b, 44, self.uplink_v6_packets);
        put(b, 48, self.downlink_v4_packets);
        put(b, 52, self.downlink_v6_packets);
        Ok(())
    }
}
/// A counted array of client statistics records.
pub type Clients<'a> = Array<'a, Client, 56>;

impl Quota {
    /// Emit a modem indication for a reached quota.
    pub fn indicate(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                kind: Kind::Indication,
                transaction,
                id: REACHED,
            },
        )?;
        let mut entry = [0; 12];
        self.write(&mut entry, 1)?;
        w.bytes(1, &entry)?;
        Ok(w.finish()?)
    }
    /// Read a modem indication for a reached quota.
    pub fn reached(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, REACHED)?;
        msg.validate(&[1], &[])?;
        Self::read(&msg.array(1)?, 1)
    }
}
/// The statistics group requested.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Group {
    /// Pipe counters.
    Pipes = 1,
    /// Filter counters.
    Rules = 2,
}
impl Group {
    fn parse(raw: u32, tag: u8) -> ServiceResult<Self> {
        match raw {
            1 => Ok(Self::Pipes),
            2 => Ok(Self::Rules),
            _ => Err(ServiceError::Value(tag)),
        }
    }
}
/// Modem statistics control.
#[derive(Clone, Copy, Debug)]
pub enum Request<'a> {
    /// Read a statistics group, optionally clearing after reading.
    Read(Group, Option<bool>),
    /// Query up to eight mux IDs or query all.
    Networks(Option<Words<'a>>),
    /// Set per-network usage quotas.
    Quotas(Quotas<'a>),
    /// Stop quota tracking.
    Stop,
    /// Enable client statistics.
    Enable(bool),
    /// Read per-client statistics.
    Clients {
        /// Client identifier or all ones for all.
        id: u32,
        /// Source pipe identifier.
        pipe: u32,
        /// Reset counters.
        reset: Option<bool>,
    },
}
impl<'a> Request<'a> {
    /// QMI message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Read(..) => STATS,
            Self::Networks(_) => APN,
            Self::Quotas(_) => QUOTA,
            Self::Stop => STOP,
            Self::Enable(_) => ENABLE_CLIENTS,
            Self::Clients { .. } => CLIENTS,
        }
    }
    /// Build a request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Read(group, reset) => {
                w.u32(1, group as u32)?;
                if let Some(v) = reset {
                    w.u8(0x10, u8::from(v))?;
                }
            }
            Self::Networks(Some(list)) => list.write(&mut w, 0x10, 8)?,
            Self::Quotas(list) => list.write(&mut w, 0x10, 8)?,
            Self::Enable(value) => w.u8(1, u8::from(value))?,
            Self::Clients { id, pipe, reset } => {
                w.u32(1, id)?;
                w.u32(2, pipe)?;
                if let Some(v) = reset {
                    w.u8(0x10, u8::from(v))?;
                }
            }
            Self::Networks(None) | Self::Stop => {}
        }
        Ok(w.finish()?)
    }
    /// Validate and borrow a statistics request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        Ok(match msg.header.id {
            STATS => {
                msg.validate(&[1], &[0x10])?;
                Self::Read(Group::parse(msg.u32(1)?, 1)?, super::flag(msg, 0x10)?)
            }
            APN => {
                msg.validate(&[], &[0x10])?;
                Self::Networks(Words::optional(msg, 0x10, 8)?)
            }
            QUOTA => {
                msg.validate(&[0x10], &[])?;
                Self::Quotas(Quotas::parse(msg.bytes(0x10)?, 0x10, 8)?)
            }
            STOP => {
                msg.validate(&[], &[])?;
                Self::Stop
            }
            ENABLE_CLIENTS => {
                msg.validate(&[1], &[])?;
                Self::Enable(service::boolean(msg.u8(1)?, 1)?)
            }
            CLIENTS => {
                msg.validate(&[1, 2], &[0x10])?;
                Self::Clients {
                    id: msg.u32(1)?,
                    pipe: msg.u32(2)?,
                    reset: super::flag(msg, 0x10)?,
                }
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
/// Data statistics reply.
#[derive(Clone, Copy, Debug, Default)]
pub struct Counters<'a> {
    /// Group, if reported.
    pub group: Option<Group>,
    /// Uplink sources.
    pub uplink: Option<Pipes<'a>>,
    /// Downlink destinations.
    pub downlink: Option<Pipes<'a>>,
    /// Downlink filter rules.
    pub rules: Option<Rules<'a>>,
}
/// Optional response data, separate from the mandatory result field.
#[derive(Clone, Copy, Debug)]
pub enum Data<'a> {
    /// Pipe or rule statistics.
    Counters(Counters<'a>),
    /// Network statistics.
    Networks(Option<Networks<'a>>),
    /// Client statistics.
    Clients(Option<Clients<'a>>),
    /// Result only.
    Ack,
}
/// Statistics response.
#[derive(Clone, Copy, Debug)]
pub struct Response<'a> {
    /// Common result.
    pub status: Status,
    /// Additional fields.
    pub data: Data<'a>,
}
impl<'a> Response<'a> {
    /// Read a statistics response including any reported counters.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, msg.header.id)?;
        let data = match msg.header.id {
            STATS => {
                msg.validate(&[RESPONSE], &[0x10, 0x11, 0x12, 0x13])?;
                Data::Counters(Counters {
                    group: msg
                        .optional_u32(0x10)?
                        .map(|n| Group::parse(n, 0x10))
                        .transpose()?,
                    uplink: Pipes::optional(msg, 0x11, 20)?,
                    downlink: Pipes::optional(msg, 0x12, 20)?,
                    rules: Rules::optional(msg, 0x13, 64)?,
                })
            }
            APN => {
                msg.validate(&[RESPONSE], &[0x10])?;
                Data::Networks(Networks::optional(msg, 0x10, 8)?)
            }
            CLIENTS => {
                msg.validate(&[RESPONSE], &[0x10])?;
                Data::Clients(Clients::optional(msg, 0x10, 64)?)
            }
            QUOTA | STOP | ENABLE_CLIENTS => {
                msg.validate(&[RESPONSE], &[])?;
                Data::Ack
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        };
        Ok(Self {
            status: msg.status()?,
            data,
        })
    }
    /// Respond to a validated request.
    pub fn write(self, dst: &mut [u8], req: Header) -> ServiceResult<usize> {
        let mut w = super::response(dst, req, req.id, self.status)?;
        match (self.data, req.id) {
            (Data::Counters(c), STATS) => {
                if let Some(g) = c.group {
                    w.u32(0x10, g as u32)?;
                }
                if let Some(v) = c.uplink {
                    v.write(&mut w, 0x11, 20)?;
                }
                if let Some(v) = c.downlink {
                    v.write(&mut w, 0x12, 20)?;
                }
                if let Some(v) = c.rules {
                    v.write(&mut w, 0x13, 64)?;
                }
            }
            (Data::Networks(n), APN) => {
                if let Some(v) = n {
                    v.write(&mut w, 0x10, 8)?;
                }
            }
            (Data::Clients(n), CLIENTS) => {
                if let Some(v) = n {
                    v.write(&mut w, 0x10, 64)?;
                }
            }
            (Data::Ack, QUOTA | STOP | ENABLE_CLIENTS) => {}
            _ => return Err(ServiceError::Unexpected(req)),
        }
        Ok(w.finish()?)
    }
}
