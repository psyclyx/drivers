//! CHRE host protocol from platform/shared/idl/host_messages.fbs.
//! One MessageContainer per packet. The two-byte host address is an
//! inline struct even when its numeric value is zero.
mod apps;
mod endpoints;
mod frame;
mod management;
mod sequence;
pub use apps::*;
use core::ffi::CStr;
pub use endpoints::*;
use flatbuffers::{Builder, Error, Offset, Result, Table};
pub use frame::{Envelope, Message, Tag};
pub use management::*;
pub use sequence::{Item, Sequence};

/// Default client value on an unrouted host message or hub broadcast.
pub const UNSPECIFIED_CLIENT: u16 = 0;
/// Host daemon's reserved client ID.
pub const DAEMON: u16 = u16::MAX;
/// Host endpoint with unspecified routing.
pub const UNSPECIFIED_ENDPOINT: u16 = 0xfffe;
/// Host endpoint for messages addressed to all clients.
pub const BROADCAST: u16 = 0xffff;

fn string(t: Table<'_>, slot: u16) -> Result<Option<&CStr>> {
    t.bytes(slot)?
        .map(|data| CStr::from_bytes_with_nul(data).map_err(|_| Error::Text))
        .transpose()
}
fn text(b: &mut Builder<'_>, value: Option<&CStr>) -> Result<Option<Offset>> {
    value.map(|s| b.bytes(s.to_bytes_with_nul())).transpose()
}
