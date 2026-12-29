//! GLINK SSR and legacy system monitor framing.
//!
//! linux: drivers/soc/qcom/msm_glink_ssr.c, do_cleanup_msg,
//! cleanup_done_msg and drivers/remoteproc/qcom_sysmon.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    error::{FRAME, NAME},
};
use hw::ByteSource;
use qmi::ssctl::{self, Event, Request, Stage};
/// Remote GLINK cleanup channel.
pub const CHANNEL: &[u8] = b"glink_ssr";
/// RPMsg system monitor endpoint.
pub const SYSMON: &[u8] = b"sys_mon";
/// Length of a cleanup request.
pub const REQUEST: usize = 48;
/// Length of a cleanup completion.
pub const REPLY: usize = 12;
/// Legacy monitor acknowledgment includes the terminator.
pub const ACK: &[u8] = b"ssr:ack\0";
/// Maximum size of a legacy request, excluding a final C terminator for events.
pub const MAX_LEGACY: usize = 49;
const SHUTDOWN: &[u8] = b"ssr:shutdown\0";
const PREFIX: &[u8] = b"ssr:";
const BEFORE_STOP: &[u8] = b":before_shutdown";

pub(crate) fn valid(name: &[u8], max: usize) -> bool {
    !name.is_empty() && name.len() <= max && !name.contains(&0)
}
/// Cleanup request for a single remote edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cleanup<'a> {
    /// Wrapping transport sequence.
    pub sequence: u32,
    /// Counted edge label without NUL.
    pub name: &'a [u8],
}
impl<'a> Cleanup<'a> {
    /// Encode a zero-padded version zero request.
    pub fn bytes(self) -> Result<[u8; REQUEST]> {
        if !valid(self.name, 31) {
            return Err(NAME);
        }
        let mut b = [0; REQUEST];
        b[8..12].copy_from_slice(&self.sequence.to_le_bytes());
        b[12..16].copy_from_slice(&(self.name.len() as u32).to_le_bytes());
        b[16..16 + self.name.len()].copy_from_slice(self.name);
        Ok(b)
    }
    /// Validate command, version, name and terminator.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() != REQUEST || bytes.u64_at(0) != 0 {
            return Err(FRAME);
        }
        let n = bytes.u32_at(12) as usize;
        let label = &bytes[16..];
        let name = label.get(..n).ok_or(FRAME)?;
        if !valid(name, 31) || label.get(n) != Some(&0) {
            return Err(FRAME);
        }
        Ok(Self {
            sequence: bytes.u32_at(8),
            name,
        })
    }
}
/// Version zero cleanup acknowledgment.
pub fn done(sequence: u32) -> [u8; REPLY] {
    let mut b = [0; REPLY];
    b[4] = 1;
    b[8..].copy_from_slice(&sequence.to_le_bytes());
    b
}
/// Decode a cleanup acknowledgment and return its sequence number.
pub fn completed(bytes: &[u8]) -> Result<u32> {
    if bytes.len() != REPLY || bytes.u32_at(0) != 0 || bytes.u32_at(4) != 1 {
        return Err(FRAME);
    }
    Ok(bytes.u32_at(8))
}
fn legacy_name(bytes: &[u8]) -> bool {
    valid(bytes, MAX_LEGACY - PREFIX.len() - BEFORE_STOP.len()) && !bytes.contains(&b':')
}
/// Encode a legacy RPMsg monitor request into caller storage.
pub fn legacy(dst: &mut [u8], request: Request<'_>) -> Result<usize> {
    let storage = Error::Invalid(Invalid::Storage);
    match request {
        Request::Shutdown => {
            dst.get_mut(..SHUTDOWN.len())
                .ok_or(storage)?
                .copy_from_slice(SHUTDOWN);
            Ok(SHUTDOWN.len())
        }
        Request::Event(Event {
            stage: Stage::BeforeShutdown,
            name,
            ..
        })
        | Request::Counted(
            Event {
                stage: Stage::BeforeShutdown,
                name,
                ..
            },
            _,
        ) => {
            if !legacy_name(name) {
                return Err(NAME);
            }
            let mid = PREFIX.len() + name.len();
            let n = mid + BEFORE_STOP.len();
            let out = dst.get_mut(..n).ok_or(storage)?;
            out[..PREFIX.len()].copy_from_slice(PREFIX);
            out[PREFIX.len()..mid].copy_from_slice(name);
            out[mid..].copy_from_slice(BEFORE_STOP);
            Ok(n)
        }
        _ => Err(Error::Unsupported(Unsupported::Legacy)),
    }
}
/// Decode a legacy monitor request. The legacy format has no source classification.
pub fn parse_legacy(bytes: &[u8]) -> Result<Request<'_>> {
    if bytes == SHUTDOWN {
        return Ok(Request::Shutdown);
    }
    let name = bytes
        .strip_prefix(PREFIX)
        .and_then(|b| b.strip_suffix(BEFORE_STOP))
        .filter(|b| legacy_name(b))
        .ok_or(FRAME)?;
    Ok(Request::Event(Event {
        name,
        stage: ssctl::Stage::BeforeShutdown,
        driven: None,
    }))
}
