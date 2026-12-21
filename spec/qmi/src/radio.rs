//! Typed requests, replies and indications for the mobile radio services.
//!
//! A method is a zero-size value. It carries the service, message number
//! and request/response types through a caller's dispatch table. A rejected
//! operation retains the full reply for service-specific error fields.
//! The transport still owns peer and transaction correlation.
//!
//! ```
//! use qmi::{Message, radio::{Empty, Method, Reply}, wds::{GetStatus, LinkStatus}};
//! let mut wire = [0; 32];
//! let n = GetStatus.write(&mut wire, 4, Empty)?;
//! let message = Message::parse(&wire[..n])?;
//! let header = message.header;
//! let Empty = GetStatus.request(message)?;
//! let n = GetStatus.success(&mut wire, header, LinkStatus { state: 2 })?;
//! let reply = Message::parse(&wire[..n])?;
//! assert!(reply.header.matches(header));
//! assert!(matches!(GetStatus.reply(reply)?, Reply::Success(LinkStatus { state: 2 })));
//! # Ok::<(), qmi::ServiceError>(())
//! ```
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceResult, Status,
    service::{expect, response},
};
mod elements;
mod schema;
pub use elements::{Long, Octets, Short, Wide};
pub(crate) use schema::{fields, methods, notices, structure};

/// Message payload outside the common response field.
pub trait Fields<'a>: Copy {
    /// Read the payload, validating the listed additional required tags
    /// alongside the schema. Higher-level callers supply the status or key.
    fn read(msg: Message<'a>, additional: &[u8]) -> ServiceResult<Self>;
    /// Append the payload after a common response or key.
    fn put(self, w: &mut Builder<'_>) -> ServiceResult<()>;
}

/// No service-specific payload.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Empty;
impl Fields<'_> for Empty {
    fn read(msg: Message<'_>, additional: &[u8]) -> ServiceResult<Self> {
        msg.validate(additional, &[])?;
        Ok(Self)
    }
    fn put(self, _: &mut Builder<'_>) -> ServiceResult<()> {
        Ok(())
    }
}

/// Negative service result after successful wire decoding.
#[derive(Clone, Copy)]
pub struct Failure<'a> {
    /// Common response, including the service error code.
    pub status: Status,
    /// Original reply. This can include identifiers or private user data.
    pub message: Message<'a>,
}
impl<'a> Failure<'a> {
    /// Parse error-only fields, without requiring fields only sent on success.
    pub fn detail<T: Fields<'a>>(self) -> ServiceResult<T> {
        T::read(self.message, &[RESPONSE])
    }
}

/// Correlated response, distinguishing an explicit refusal from a broken link.
#[derive(Clone, Copy)]
pub enum Reply<'a, T> {
    /// Decoded response.
    Success(T),
    /// Service failure. Retry policy belongs to the caller.
    Rejected(Failure<'a>),
}

/// A request/response pair for one service.
pub trait Method: Copy {
    /// QRTR service identifier.
    const SERVICE: u32;
    /// QMI message number.
    const ID: u16;
    /// Request fields.
    type Input<'a>: Fields<'a>;
    /// Response fields on success.
    type Output<'a>: Fields<'a>;
    /// Encode one request in caller storage.
    fn write(self, dst: &mut [u8], tx: u16, fields: Self::Input<'_>) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(tx, Self::ID))?;
        fields.put(&mut w)?;
        Ok(w.finish()?)
    }
    /// Decode one request, including required fields.
    fn request(self, msg: Message<'_>) -> ServiceResult<Self::Input<'_>> {
        expect(msg, Kind::Request, Self::ID)?;
        Self::Input::read(msg, &[])
    }
    /// Return a successful response to the provided request header.
    fn success(
        self,
        dst: &mut [u8],
        request: Header,
        fields: Self::Output<'_>,
    ) -> ServiceResult<usize> {
        let mut w = response(dst, request, Self::ID, Status::OK)?;
        fields.put(&mut w)?;
        Ok(w.finish()?)
    }
    /// Decode a response after checking its route and transaction.
    fn reply(self, msg: Message<'_>) -> ServiceResult<Reply<'_, Self::Output<'_>>> {
        expect(msg, Kind::Response, Self::ID)?;
        let status = msg.status()?;
        if status.is_ok() {
            Ok(Reply::Success(Self::Output::read(msg, &[RESPONSE])?))
        } else {
            Ok(Reply::Rejected(Failure {
                status,
                message: msg,
            }))
        }
    }
}

/// A service event, including asynchronous completions.
pub trait Notice: Copy {
    /// QRTR service identifier.
    const SERVICE: u32;
    /// QMI indication number.
    const ID: u16;
    /// Fields delivered by this event.
    type Data<'a>: Fields<'a>;
    /// Decode one indication.
    fn read(self, msg: Message<'_>) -> ServiceResult<Self::Data<'_>> {
        expect(msg, Kind::Indication, Self::ID)?;
        Self::Data::read(msg, &[])
    }
    /// Encode an event with the provided indication counter.
    fn write(self, dst: &mut [u8], tx: u16, fields: Self::Data<'_>) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                transaction: tx,
                ..Header::indication(Self::ID)
            },
        )?;
        fields.put(&mut w)?;
        Ok(w.finish()?)
    }
}
fields! {
    /// A transaction on this specific service and client.
    #[derive(Debug, PartialEq, Eq)]
    Transaction {
        required { 0x01 id:u16 => "Transaction to cancel." }
        optional {}
    }
}
fields! {
    /// Service-local command bit map.
    #[derive(Debug, Default)]
    Supported<'a> {
        required {}
        optional { 0x10 bits:Long<'a> => "Least significant bit first." }
    }
}
impl Supported<'_> {
    /// `None` when no capability list was returned.
    pub fn supports(&self, id: u16) -> Option<bool> {
        let b = self.bits?.0;
        Some(
            b.get(usize::from(id / 8))
                .is_some_and(|v| *v & (1 << (id % 8)) != 0),
        )
    }
}
fields! {
    /// Mandatory subscription selector for multi-SIM operation.
    #[derive(Debug, PartialEq, Eq)]
    Bind {
        required { 0x01 subscription:u32 => "Service subscription number." }
        optional {}
    }
}
fields! {
    /// Active subscription reported by a service.
    #[derive(Debug, Default, PartialEq, Eq)]
    Bound {
        required {}
        optional { 0x10 subscription:u32 => "Service subscription number." }
    }
}
