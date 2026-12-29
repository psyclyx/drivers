//! Thermal Mitigation Device service version one.
use super::{name, put};
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// QRTR service number.
pub const SERVICE: u32 = 0x18;
/// Change a mitigation vote.
pub const SET: u16 = 0x21;
/// Query applied and requested levels.
pub const GET: u16 = 0x22;
/// Subscribe to level changes.
pub const REGISTER: u16 = 0x23;
/// Stop level notifications.
pub const DEREGISTER: u16 = 0x24;
/// Mitigation level change.
pub const REPORT: u16 = 0x25;
/// Largest TMD request including QMI header.
pub const MAX_REQUEST: usize = crate::HEADER + 40;
/// Largest TMD response including QMI header.
pub const MAX_RECEIVE: usize = crate::HEADER + 1099;
/// The same for the list with its extension, which a 6.12 host knows.
/// linux: TMD_GET_MITIGATION_DEVICE_LIST_RESP_MSG_V01_MAX_MSG_LEN
pub const MAX_EXTENDED: usize = crate::HEADER + 3279;
/// Operation on one mitigation device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Apply the specified mitigation level.
    Set(u8),
    /// Read effective and requested levels.
    Get,
    /// Enable or disable notifications.
    Subscribe(bool),
}

impl Action {
    /// Operation message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Set(_) => SET,
            Self::Get => GET,
            Self::Subscribe(true) => REGISTER,
            Self::Subscribe(false) => DEREGISTER,
        }
    }
}
/// Mitigation control request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request<'a> {
    /// Cooling device name.
    pub name: &'a [u8],
    /// Requested operation.
    pub action: Action,
}

impl<'a> Request<'a> {
    /// Write a device request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.action.id()))?;
        put(&mut w, self.name)?;
        if let Action::Set(level) = self.action {
            w.u8(2, level)?;
        }
        Ok(w.finish()?)
    }
    /// Validate and decode a device request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        let h = msg.header;
        service::expect(msg, Kind::Request, h.id)?;
        let action = match h.id {
            SET => Action::Set(msg.u8(2)?),
            GET => Action::Get,
            REGISTER | DEREGISTER => Action::Subscribe(h.id == REGISTER),
            _ => return Err(ServiceError::Unexpected(h)),
        };
        msg.validate(if h.id == SET { &[1, 2] } else { &[1] }, &[])?;
        Ok(Self {
            name: name(msg)?,
            action,
        })
    }
}
/// Control result and optional levels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response {
    /// Remote status.
    pub status: Status,
    /// Applied level, for a query.
    pub current: Option<u8>,
    /// Requested level, for a query.
    pub requested: Option<u8>,
}

const fn valid(id: u16) -> bool {
    matches!(id, SET | GET | REGISTER | DEREGISTER)
}
impl Response {
    /// Encode a reply.
    pub fn write(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        if request.kind != Kind::Request
            || !valid(request.id)
            || request.id != GET && (self.current.is_some() || self.requested.is_some())
        {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(self.status)?;
        if let Some(v) = self.current {
            w.u8(0x10, v)?;
        }
        if let Some(v) = self.requested {
            w.u8(0x11, v)?;
        }
        Ok(w.finish()?)
    }
    /// Decode a reply.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        let h = msg.header;
        if h.kind != Kind::Response || !valid(h.id) {
            return Err(ServiceError::Unexpected(h));
        }
        let (current, requested) = if h.id == GET {
            msg.validate(&[RESPONSE], &[0x10, 0x11])?;
            (msg.optional_u8(0x10)?, msg.optional_u8(0x11)?)
        } else {
            msg.validate(&[RESPONSE], &[])?;
            (None, None)
        };
        Ok(Self {
            status: msg.status()?,
            current,
            requested,
        })
    }
}
/// Mitigation level indication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Cooling device name.
    pub name: &'a [u8],
    /// Current mitigation level.
    pub current: u8,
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
        w.u8(2, self.current)?;
        Ok(w.finish()?)
    }
    /// Validate and decode an indication.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, REPORT)?;
        msg.validate(&[1, 2], &[])?;
        Ok(Self {
            name: name(msg)?,
            current: msg.u8(2)?,
        })
    }
}
