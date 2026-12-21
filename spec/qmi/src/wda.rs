//! Wireless Data Administrative service v01. Set requests and replies
//! use different tag numbers for the uplink aggregation limits.
//! linux: techpack/datarmnet/core/wda_qmi.c.
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status,
    data::Endpoint,
    service::{self, flag},
};
/// WDA service number.
pub const SERVICE: u32 = 0x1a;
/// QMI major version.
pub const VERSION: u8 = 1;
/// Propose a data format.
pub const SET: u16 = 0x20;
/// Query the active data format.
pub const GET: u16 = 0x21;
/// Configure power-save notifications.
pub const POWER: u16 = 0x2d;
/// Enter or exit power saving.
pub const ENABLE: u16 = 0x2e;
/// Loopback request or indication.
pub const LOOPBACK: u16 = 0x2f;
/// Set Ethernet PDU capability.
pub const CAPABILITY: u16 = 0x30;
/// Get Ethernet hardware configuration.
pub const ETHERNET: u16 = 0x33;
/// Raw IP link layer.
pub const RAW: u32 = 2;
/// MAP aggregation without checksum extensions.
pub const QMAP: u32 = 5;
/// MAP v4.
pub const V4: u32 = 8;
/// MAP v5.
pub const V5: u32 = 9;
/// Power saving for downlink burst markers.
pub const MARKERS: u32 = 1;
/// Power saving for flow control.
pub const FLOW: u32 = 2;
/// Request every supported power-save feature.
pub const ALL: u32 = 0x7fff_ffff;
/// Aggregation for one direction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Aggregation {
    /// Selected protocol, including `QMAP`, `V4` or `V5`.
    pub protocol: Option<u32>,
    /// Datagram count limit.
    pub packets: Option<u32>,
    /// Aggregate size limit in bytes.
    pub bytes: Option<u32>,
}

/// Data format common to a set request and format response.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Format {
    /// Enable the additional QoS header.
    pub qos: Option<bool>,
    /// Link layer protocol.
    pub link: Option<u32>,
    /// Uplink aggregation.
    pub up: Aggregation,
    /// Downlink aggregation.
    pub down: Aggregation,
    /// Network datagram pointer signature.
    pub signature: Option<u32>,
}

impl Format {
    /// Propose a raw IP session without a QoS header.
    pub const fn raw(up: Aggregation, down: Aggregation) -> Self {
        Self {
            qos: Some(false),
            link: Some(RAW),
            up,
            down,
            signature: None,
        }
    }
    fn put(&self, w: &mut Builder<'_>, up: u8) -> ServiceResult<()> {
        if let Some(v) = self.qos {
            w.u8(0x10, u8::from(v))?;
        }
        for (tag, value) in [
            (0x11, self.link),
            (0x12, self.up.protocol),
            (0x13, self.down.protocol),
            (0x14, self.signature),
            (0x15, self.down.packets),
            (0x16, self.down.bytes),
            (up, self.up.packets),
            (up + 1, self.up.bytes),
        ] {
            if let Some(v) = value {
                w.u32(tag, v)?;
            }
        }
        Ok(())
    }
    fn parse(msg: Message<'_>, up: u8) -> ServiceResult<Self> {
        Ok(Self {
            qos: flag(msg, 0x10)?,
            link: msg.optional_u32(0x11)?,
            up: Aggregation {
                protocol: msg.optional_u32(0x12)?,
                packets: msg.optional_u32(up)?,
                bytes: msg.optional_u32(up + 1)?,
            },
            down: Aggregation {
                protocol: msg.optional_u32(0x13)?,
                packets: msg.optional_u32(0x15)?,
                bytes: msg.optional_u32(0x16)?,
            },
            signature: msg.optional_u32(0x14)?,
        })
    }
}
/// Negotiated data format.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Current {
    /// Effective format and limits.
    pub format: Format,
    /// Minimum download padding.
    pub padding: Option<u32>,
    /// Flow control supported.
    pub flow: Option<bool>,
}

/// Modem loopback request or indication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Loopback {
    /// Loopback state.
    pub enabled: bool,
    /// Number of copies per packet.
    pub replication: Option<u32>,
}

impl Loopback {
    fn put(self, w: &mut Builder<'_>) -> ServiceResult<()> {
        w.u8(1, u8::from(self.enabled))?;
        if let Some(n) = self.replication {
            w.u32(0x10, n)?;
        }
        Ok(())
    }
    fn read(msg: Message<'_>) -> ServiceResult<Self> {
        msg.validate(&[1], &[0x10])?;
        Ok(Self {
            enabled: service::boolean(msg.u8(1)?, 1)?,
            replication: msg.optional_u32(0x10)?,
        })
    }
    /// Write a modem indication.
    pub fn indicate(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                transaction,
                ..Header::indication(LOOPBACK)
            },
        )?;
        self.put(&mut w)?;
        Ok(w.finish()?)
    }
    /// Parse a modem indication.
    pub fn indication(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, LOOPBACK)?;
        Self::read(msg)
    }
}
/// WDA operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Set a format for the given endpoint or service default.
    Set(Format, Option<Endpoint>),
    /// Read the current format.
    Get(Option<Endpoint>),
    /// Request power-save features.
    Power(Endpoint, Option<u32>),
    /// Enter or exit power saving.
    Enable(bool),
    /// Configure loopback.
    Loopback(Loopback),
    /// Ethernet PDU support.
    Capability(Endpoint, Option<u8>),
    /// Read the Ethernet hardware configuration.
    Ethernet,
}

impl Request {
    /// Service operation number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Set(..) => SET,
            Self::Get(_) => GET,
            Self::Power(..) => POWER,
            Self::Enable(_) => ENABLE,
            Self::Loopback(_) => LOOPBACK,
            Self::Capability(..) => CAPABILITY,
            Self::Ethernet => ETHERNET,
        }
    }
    /// Encode a request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Set(f, ep) => {
                f.put(&mut w, 0x1b)?;
                if let Some(v) = ep {
                    w.bytes(0x17, &v.bytes())?;
                }
            }
            Self::Get(Some(ep)) => w.bytes(0x10, &ep.bytes())?,
            Self::Power(ep, mask) => {
                w.bytes(1, &ep.bytes())?;
                if let Some(v) = mask {
                    w.u32(0x10, v)?;
                }
            }
            Self::Enable(enable) => w.u8(1, u8::from(enable))?,
            Self::Loopback(l) => l.put(&mut w)?,
            Self::Capability(ep, value) => {
                w.bytes(1, &ep.bytes())?;
                if let Some(v) = value {
                    w.u8(0x15, v)?;
                }
            }
            Self::Get(None) | Self::Ethernet => {}
        }
        Ok(w.finish()?)
    }
    /// Decode a request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        Ok(match msg.header.id {
            SET => {
                msg.validate(
                    &[],
                    &[0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x1b, 0x1c],
                )?;
                Self::Set(Format::parse(msg, 0x1b)?, Endpoint::optional(msg, 0x17)?)
            }
            GET => {
                msg.validate(&[], &[0x10])?;
                Self::Get(Endpoint::optional(msg, 0x10)?)
            }
            POWER => {
                msg.validate(&[1], &[0x10])?;
                Self::Power(Endpoint::read(msg.array(1)?), msg.optional_u32(0x10)?)
            }
            ENABLE => {
                msg.validate(&[1], &[])?;
                Self::Enable(service::boolean(msg.u8(1)?, 1)?)
            }
            LOOPBACK => Self::Loopback(Loopback::read(msg)?),
            CAPABILITY => {
                msg.validate(&[1], &[0x15])?;
                Self::Capability(Endpoint::read(msg.array(1)?), msg.optional_u8(0x15)?)
            }
            ETHERNET => {
                msg.validate(&[], &[])?;
                Self::Ethernet
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
/// WDA response payload following the common status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    /// Negotiated protocol and aggregation limits.
    Format(Current),
    /// Supported power-save configuration mask.
    Power(Option<u32>),
    /// Ethernet PDU capability.
    Capability(Option<u8>),
    /// Hardware configuration code.
    Ethernet(Option<u32>),
    /// No additional fields.
    Done,
}

impl Reply {
    /// Write a reply to a matching operation.
    pub fn write(self, dst: &mut [u8], req: Header, status: Status) -> ServiceResult<usize> {
        let mut w = service::response(dst, req, req.id, status)?;
        match (req.id, self) {
            (SET | GET, Self::Format(v)) => {
                v.format.put(&mut w, 0x17)?;
                if let Some(n) = v.padding {
                    w.u32(0x1a, n)?;
                }
                if let Some(flow) = v.flow {
                    w.u8(0x1b, u8::from(flow))?;
                }
            }
            (POWER, Self::Power(value)) | (ETHERNET, Self::Ethernet(value)) => {
                if let Some(v) = value {
                    w.u32(0x10, v)?;
                }
            }
            (CAPABILITY, Self::Capability(value)) => {
                if let Some(v) = value {
                    w.u8(0x15, v)?;
                }
            }
            (ENABLE | LOOPBACK, Self::Done) => {}
            _ => return Err(ServiceError::Unexpected(req)),
        }
        Ok(w.finish()?)
    }
    /// Parse after matching the transaction with the request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<(Status, Self)> {
        service::expect(msg, Kind::Response, msg.header.id)?;
        let body = match msg.header.id {
            SET | GET => {
                msg.validate(
                    &[RESPONSE],
                    &[
                        0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x1a, 0x1b,
                    ],
                )?;
                Self::Format(Current {
                    format: Format::parse(msg, 0x17)?,
                    padding: msg.optional_u32(0x1a)?,
                    flow: flag(msg, 0x1b)?,
                })
            }
            POWER | ETHERNET => {
                msg.validate(&[RESPONSE], &[0x10])?;
                let value = msg.optional_u32(0x10)?;
                if msg.header.id == POWER {
                    Self::Power(value)
                } else {
                    Self::Ethernet(value)
                }
            }
            CAPABILITY => {
                msg.validate(&[RESPONSE], &[0x15])?;
                Self::Capability(msg.optional_u8(0x15)?)
            }
            ENABLE | LOOPBACK => {
                msg.validate(&[RESPONSE], &[])?;
                Self::Done
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        };
        Ok((msg.status()?, body))
    }
}
