//! Thermal Sensor service. Version two has the same registration and report
//! under other IDs. There temperatures are signed millidegrees instead of
//! binary32, so the parsers leave it to the ID what the value is.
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
/// Version two. linux: thermal_sensor_service_v02.h
pub mod v2 {
    use crate::{
        Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
    };
    /// Service version for the lookup.
    pub const VERSION: u8 = 2;
    /// Number of sensors.
    pub const TOTAL: u16 = 0x30;
    /// One page of the sensor names.
    pub const LIST: u16 = 0x31;
    /// Like [`super::REGISTER`].
    pub const REGISTER: u16 = 0x32;
    /// Like [`super::REPORT`].
    pub const REPORT: u16 = 0x33;
    /// Names on a page. All pages but the last are full.
    pub const PAGE: usize = 96;
    /// Largest response including QMI header.
    pub const MAX_RECEIVE: usize = crate::HEADER + 3179;
    /// Ask for the number of sensors.
    pub fn count(dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        Ok(Header::request(transaction, TOTAL).encode(dst, &[])?)
    }
    /// Answer it.
    pub fn counted(
        dst: &mut [u8],
        request: Header,
        status: Status,
        total: u32,
    ) -> ServiceResult<usize> {
        if request.kind != Kind::Request || request.id != TOTAL {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(status)?;
        w.u32(3, total)?;
        Ok(w.finish()?)
    }
    /// Number of sensors. A rejection need not have one.
    pub fn total(msg: Message<'_>) -> ServiceResult<(Status, u32)> {
        service::expect(msg, Kind::Response, TOTAL)?;
        let status = msg.status()?;
        if !status.is_ok() {
            return Ok((status, 0));
        }
        msg.validate(&[RESPONSE, 3], &[])?;
        Ok((status, msg.u32(3)?))
    }
    /// Ask for a page of names, from zero.
    pub fn list(dst: &mut [u8], transaction: u16, page: u32) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, LIST))?;
        w.u32(1, page)?;
        Ok(w.finish()?)
    }
    /// The page that is asked for.
    pub fn page(msg: Message<'_>) -> ServiceResult<u32> {
        service::expect(msg, Kind::Request, LIST)?;
        msg.validate(&[1], &[])?;
        Ok(msg.u32(1)?)
    }
}
/// The message of either version.
fn either(id: u16, one: u16, two: u16) -> u16 {
    if id == two { two } else { one }
}
/// Threshold configuration and sample request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registration<'a> {
    /// Sensor name.
    pub name: &'a [u8],
    /// Send a current temperature indication.
    pub current: bool,
    /// High threshold, binary32 bits or millidegrees.
    pub high: Option<u32>,
    /// Low threshold, binary32 bits or millidegrees.
    pub low: Option<u32>,
    /// Sequence returned by a solicited indication.
    pub sequence: Option<u32>,
}

impl<'a> Registration<'a> {
    /// Encode a request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        self.encode(dst, Header::request(transaction, REGISTER))
    }
    /// Encode a request of version two.
    pub fn write_v2(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        self.encode(dst, Header::request(transaction, v2::REGISTER))
    }
    fn encode(self, dst: &mut [u8], header: Header) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, header)?;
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
        let id = either(msg.header.id, REGISTER, v2::REGISTER);
        service::expect(msg, Kind::Request, id)?;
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
    if request.kind != Kind::Request || !matches!(request.id, REGISTER | v2::REGISTER) {
        return Err(ServiceError::Unexpected(request));
    }
    let mut w = Builder::new(dst, request.response())?;
    w.status(status)?;
    Ok(w.finish()?)
}
/// Validate and decode a registration response.
pub fn status(msg: Message<'_>) -> ServiceResult<Status> {
    let id = either(msg.header.id, REGISTER, v2::REGISTER);
    service::expect(msg, Kind::Response, id)?;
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
    /// Temperature, binary32 bits or millidegrees.
    pub temperature: Option<u32>,
    /// Optional echoed sequence.
    pub sequence: Option<u32>,
}

impl<'a> Report<'a> {
    /// Write an indication.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        self.encode(dst, transaction, REPORT)
    }
    /// Write an indication of version two.
    pub fn write_v2(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        self.encode(dst, transaction, v2::REPORT)
    }
    fn encode(self, dst: &mut [u8], transaction: u16, id: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                transaction,
                ..Header::indication(id)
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
        let id = either(msg.header.id, REPORT, v2::REPORT);
        service::expect(msg, Kind::Indication, id)?;
        msg.validate(&[1, 2], &[0x10, 0x11])?;
        Ok(Self {
            name: name(msg)?,
            cause: Cause::parse(msg.u32(2)?)?,
            temperature: msg.optional_u32(0x10)?,
            sequence: msg.optional_u32(0x11)?,
        })
    }
}
