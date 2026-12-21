//! Service listener and protection domain restart messages.
use super::name;
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// Service notifier, with a distinct QRTR instance per domain.
pub const SERVICE: u32 = 0x42;
/// Enable or disable service state updates.
pub const REGISTER: u16 = 0x20;
/// Query the current state.
pub const QUERY: u16 = 0x21;
/// Service state change indication.
pub const UPDATED: u16 = 0x22;
/// Acknowledge an indication.
pub const ACK: u16 = 0x23;
/// Restart the named protection domain.
pub const RESTART: u16 = 0x24;
/// Maximum request packet length.
pub const MAX_REQUEST: usize = crate::HEADER + 72;
/// Maximum response or indication packet length.
pub const MAX_RECEIVE: usize = crate::HEADER + 79;
/// Remote service state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum State {
    /// Unavailable.
    Down = 0x0fff_ffff,
    /// Available.
    Up = 0x1fff_ffff,
    /// Going offline.
    EarlyDown = 0x2fff_ffff,
    /// Awaiting initialization.
    Uninitialized = 0x7fff_ffff,
}
impl State {
    /// Decode the signed four-byte enumeration as raw bits.
    pub const fn parse(value: u32, tag: u8) -> ServiceResult<Self> {
        match value {
            0x0fff_ffff => Ok(Self::Down),
            0x1fff_ffff => Ok(Self::Up),
            0x2fff_ffff => Ok(Self::EarlyDown),
            0x7fff_ffff => Ok(Self::Uninitialized),
            _ => Err(ServiceError::Value(tag)),
        }
    }
}
/// Action on a service path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Change listener registration.
    Register(bool),
    /// Report the current service state.
    Query,
    /// Acknowledge a nested notification transaction.
    Acknowledge(u16),
    /// Restart the protection domain.
    Restart,
}
impl Action {
    /// Message number for this operation.
    pub const fn id(self) -> u16 {
        match self {
            Self::Register(_) => REGISTER,
            Self::Query => QUERY,
            Self::Acknowledge(_) => ACK,
            Self::Restart => RESTART,
        }
    }
}
/// One control request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request<'a> {
    /// Name supplied by the locator.
    pub name: &'a [u8],
    /// Service action.
    pub action: Action,
}
impl<'a> Request<'a> {
    /// Encode a complete request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.action.id()))?;
        if let Action::Register(enable) = self.action {
            w.u8(1, u8::from(enable))?;
            w.bytes(2, name(self.name, 2)?)?;
        } else {
            w.bytes(1, name(self.name, 1)?)?;
            if let Action::Acknowledge(id) = self.action {
                w.u16(2, id)?;
            }
        }
        Ok(w.finish()?)
    }
    /// Decode the path and action, validating required fields.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        let header = msg.header;
        service::expect(msg, Kind::Request, header.id)?;
        let (action, tag) = match header.id {
            REGISTER => {
                msg.validate(&[1, 2], &[])?;
                (Action::Register(service::boolean(msg.u8(1)?, 1)?), 2)
            }
            QUERY | RESTART => {
                msg.validate(&[1], &[])?;
                (
                    if header.id == QUERY {
                        Action::Query
                    } else {
                        Action::Restart
                    },
                    1,
                )
            }
            ACK => {
                msg.validate(&[1, 2], &[])?;
                (Action::Acknowledge(msg.u16(2)?), 1)
            }
            _ => return Err(ServiceError::Unexpected(header)),
        };
        Ok(Self {
            name: name(msg.bytes(tag)?, tag)?,
            action,
        })
    }
}
/// Result of a listener, query, acknowledgement or restart request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// QMI status.
    pub status: Status,
    /// Optional current state, only in registration and query responses.
    pub current: Option<State>,
}
fn supports_state(header: Header) -> ServiceResult<bool> {
    match header.id {
        REGISTER | QUERY => Ok(true),
        ACK | RESTART => Ok(false),
        _ => Err(ServiceError::Unexpected(header)),
    }
}
impl Response {
    /// Write a response to a recognized request.
    pub fn write(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        if request.kind != Kind::Request || !supports_state(request)? && self.current.is_some() {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(self.status)?;
        if let Some(state) = self.current {
            w.u32(0x10, state as u32)?;
        }
        Ok(w.finish()?)
    }
    /// Decode a response. The transaction layer checks correlation.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, msg.header.id)?;
        let state = supports_state(msg.header)?;
        msg.validate(&[RESPONSE], if state { &[0x10] } else { &[] })?;
        let current = if state && msg.get(0x10)?.is_some() {
            Some(State::parse(msg.u32(0x10)?, 0x10)?)
        } else {
            None
        };
        Ok(Self {
            status: msg.status()?,
            current,
        })
    }
}
/// Service state update. Its nested ID is independent of the header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Update<'a> {
    /// Current state.
    pub current: State,
    /// Affected service path.
    pub name: &'a [u8],
    /// Transaction to return in the ACK request.
    pub transaction: u16,
}
impl<'a> Update<'a> {
    /// Encode a complete asynchronous update.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                transaction,
                ..Header::indication(UPDATED)
            },
        )?;
        w.u32(1, self.current as u32)?;
        w.bytes(2, name(self.name, 2)?)?;
        w.u16(3, self.transaction)?;
        Ok(w.finish()?)
    }
    /// Validate and decode the update.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, UPDATED)?;
        msg.validate(&[1, 2, 3], &[])?;
        Ok(Self {
            current: State::parse(msg.u32(1)?, 1)?,
            name: name(msg.bytes(2)?, 2)?,
            transaction: msg.u16(3)?,
        })
    }
    /// Form an acknowledgement, retaining the service transaction ID.
    pub const fn acknowledge(self) -> Request<'a> {
        Request {
            name: self.name,
            action: Action::Acknowledge(self.transaction),
        }
    }
}
