//! Qualcomm Trusted Execution Environment object and application messages.
//!
//! [`Message`] snapshots the argument table and validates all buffer
//! offsets against the enclosing region. Keep the original request in
//! private memory to check [`Message::read_reply`]. [`Releases`] reads
//! asynchronous release records from the unused outbound tail.
//!
//! [`app`] checks QSEE feature results, names, command geometry and
//! the listener protocol shared with the object transport.
//!
//! Linux sources: drivers/soc/qcom/smcinvoke.c and
//! drivers/tee/qcomtee/{qcomtee_msg.h,core.c,async.c}.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod app;
mod message;
mod object;
#[cfg(kani)]
mod proofs;
mod release;
pub use message::{
    Arguments, Buffer, Class, Counts, Header, Kind, MAX_ARGS, MAX_PER_KIND, Message,
};
pub use object::{
    FEATURE_QTEE_ID, FEATURE_VERSION, Mapping, Object, Operation, Response, Role, Status, Version,
};
pub use release::{ASYNC_VERSION, Release, Releases, encode_release};
/// Transport validation failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Invalid application name.
    Name,
    /// Record is too short or exceeds the wire width.
    Length,
    /// Too many parameters or an invalid parameter index.
    Count,
    /// Invalid or unexpected object identifier.
    Object,
    /// Unsupported method or reserved transport flags.
    Operation,
    /// Unaligned, overlapping or noncanonical buffer offset.
    Offset,
    /// Response differs from the issued request.
    Reply,
    /// Unknown asynchronous protocol version.
    Version,
    /// Invalid physical memory mapping.
    Mapping,
    /// Unrecognized monitor response.
    Result,
}

/// Checked transport operation.
pub type Result<T> = core::result::Result<T, Error>;
