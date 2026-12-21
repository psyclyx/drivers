//! Thermal Sensor service version one.
use super::{name, put};
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// QRTR service number.
pub const SERVICE: u32 = 0x17;
/// Configure notifications or request a current temperature report.
pub const REGISTER: u16 = 0x21;
/// Temperature report indication.
pub const REPORT: u16 = 0x22;
/// Largest sensor request including QMI header.
pub const MAX_REQUEST: usize = crate::HEADER + 61;
/// Largest sensor response including QMI header.
pub const MAX_RECEIVE: usize = crate::HEADER + 3183;
/// Threshold configuration and sample request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registration<'a> {
    /// Sensor name.
    pub name: &'a [u8],
    /// Send a current temperature indication.
    pub current: bool,
    /// High threshold, binary32 bits.
    pub high: Option<u32>,
    /// Low threshold, binary32 bits.
    pub low: Option<u32>,
    /// Sequence returned by a solicited indication.
    pub sequence: Option<u32>,
}

impl<'a> Registration<'a> {
    /// Encode a request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, REGISTER))?;
        put(&mut w, self.name)?;
        w.u8(2, u8::from(self.current))?;
        if let Some(v) = self.high {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.low {
            w.u32(0x11, v)?;
        }
        if let Some(v) = self.sequence {
            w.u32(0x12, v)?;
        }
        Ok(w.finish()?)
    }
    /// Decode a request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, REGISTER)?;
        msg.validate(&[1, 2], &[0x10, 0x11, 0x12])?;
        Ok(Self {
            name: name(msg)?,
            current: service::boolean(msg.u8(2)?, 2)?,
            high: msg.optional_u32(0x10)?,
            low: msg.optional_u32(0x11)?,
            sequence: msg.optional_u32(0x12)?,
        })
    }
}
/// Write a registration response.
pub fn reply(dst: &mut [u8], request: Header, status: Status) -> ServiceResult<usize> {
    if request.kind != Kind::Request || request.id != REGISTER {
        return Err(ServiceError::Unexpected(request));
    }
    let mut w = Builder::new(dst, request.response())?;
    w.status(status)?;
    Ok(w.finish()?)
}
/// Validate and decode a registration response.
pub fn status(msg: Message<'_>) -> ServiceResult<Status> {
    service::expect(msg, Kind::Response, REGISTER)?;
    msg.validate(&[RESPONSE], &[])?;
    Ok(msg.status()?)
}
/// Report reason.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Cause {
    /// Current sample.
    Current = 0,
    /// Upper trip point.
    High = 1,
    /// Lower trip point.
    Low = 2,
}

impl Cause {
    /// Validate the signed four-byte report reason.
    pub const fn parse(value: u32) -> ServiceResult<Self> {
        match value {
            0 => Ok(Self::Current),
            1 => Ok(Self::High),
            2 => Ok(Self::Low),
            _ => Err(ServiceError::Value(2)),
        }
    }
}
/// Temperature indication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Sensor name.
    pub name: &'a [u8],
    /// Report trigger.
    pub cause: Cause,
    /// Temperature, binary32 bits.
    pub temperature: Option<u32>,
    /// Optional echoed sequence.
    pub sequence: Option<u32>,
}

impl<'a> Report<'a> {
    /// Write an indication.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                transaction,
                ..Header::indication(REPORT)
            },
        )?;
        put(&mut w, self.name)?;
        w.u32(2, self.cause as u32)?;
        if let Some(v) = self.temperature {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.sequence {
            w.u32(0x11, v)?;
        }
        Ok(w.finish()?)
    }
    /// Decode an indication.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, REPORT)?;
        msg.validate(&[1, 2], &[0x10, 0x11])?;
        Ok(Self {
            name: name(msg)?,
            cause: Cause::parse(msg.u32(2)?)?,
            temperature: msg.optional_u32(0x10)?,
            sequence: msg.optional_u32(0x11)?,
        })
    }
}
