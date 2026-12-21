//! Firmware service for RPM v0 and v1. Independently decodes request
//! frames, records applied fields and generates success and error replies.
#![forbid(unsafe_code)]
pub mod link;
use hw::Kind;
use ipc::Packet;
use qcom_rpm::{Config, Rejection, Timeouts, Version};
use rpm::{Resource, Set, Vote};
use rpm_model::Model;
use std::collections::VecDeque;
/// Test adapter with an immediate sleep context.
pub const CONFIG: Config = Config {
    version: Version::V0,
    defer_sleep: false,
    timeouts: Timeouts::LINUX,
};
/// One decoded request.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Request {
    /// Message version.
    pub version: Version,
    /// Sequence.
    pub id: u32,
    /// Power context.
    pub set: Set,
    /// Target.
    pub resource: Resource,
    /// Requests in order.
    pub fields: Vec<Vote>,
}

fn get(body: &[u8], offset: usize) -> Option<u32> {
    Some(u32::from_le_bytes(
        body.get(offset..offset + 4)?.try_into().ok()?,
    ))
}
impl Request {
    /// Decode the packed controller message as seen by firmware.
    pub fn decode(data: &[u8]) -> Option<Self> {
        let cmd = get(data, 0)?;
        let (version, id, set, kind, instance, mut rest) = match cmd {
            0x0071_6572 => {
                if data.len() < 28
                    || get(data, 4)? as usize != data.len() - 8
                    || get(data, 24)? as usize != data.len() - 28
                {
                    return None;
                }
                (
                    Version::V0,
                    get(data, 8)?,
                    get(data, 12)?,
                    get(data, 16)?,
                    get(data, 20)?,
                    &data[28..],
                )
            }
            _ if cmd >> 16 == 0x100 => {
                let desc = get(data, 12)?;
                if (cmd & 0xffff) as usize != data.len() - 4
                    || (desc & 0xffff) as usize != data.len() - 16
                {
                    return None;
                }
                (
                    Version::V1,
                    get(data, 4)?,
                    desc >> 28,
                    get(data, 8)?,
                    desc >> 16 & 0xfff,
                    &data[16..],
                )
            }
            _ => return None,
        };
        if id < 2 || set > 1 || rest.is_empty() {
            return None;
        }
        let set = if set == 0 { Set::Active } else { Set::Sleep };
        let mut fields = Vec::new();
        while !rest.is_empty() {
            let key = get(rest, 0)?;
            let n = get(rest, 4)? as usize;
            let field = match n {
                0 => Vote::release(key),
                4 => Vote::word(key, get(rest, 8)?),
                8 => Vote::wide(key, u64::from_le_bytes(rest.get(8..16)?.try_into().ok()?)),
                _ => return None,
            };
            fields.push(field);
            rest = rest.get(8 + n..)?;
        }
        Some(Self {
            version,
            id,
            set,
            resource: Resource { kind, id: instance },
            fields,
        })
    }
}
fn append(data: &mut Vec<u8>, v: u32) {
    data.extend(v.to_le_bytes());
}
/// Construct an ACK or NACK in the requested firmware dialect.
pub fn reply(version: Version, id: u32, error: Option<Rejection>) -> Vec<u8> {
    let mut data = Vec::new();
    match version {
        Version::V0 => {
            data.extend(b"req\0\0\0\0\0msg#");
            append(&mut data, 4);
            append(&mut data, id);
            if let Some(e) = error {
                let reason: &[u8] = if e == Rejection::Missing {
                    b"resource does not exist\0"
                } else {
                    b"invalid\0"
                };
                data.extend(b"err\0");
                append(&mut data, reason.len() as u32);
                data.extend(reason);
                data.resize(data.len().next_multiple_of(4), 0);
            }
            let n = data.len() as u32 - 8;
            data[4..8].copy_from_slice(&n.to_le_bytes());
        }
        Version::V1 => {
            if let Some(e) = error {
                append(&mut data, 0x0104_0008);
                append(&mut data, id);
                append(&mut data, if let Rejection::Code(k) = e { k } else { 1 });
            } else {
                append(&mut data, 0x0103_0004);
                append(&mut data, id);
            }
        }
    }
    data
}
/// Packet endpoint. Responses can be queued to simulate out-of-order
/// delivery, a cancelled transaction or an early negative reply.
#[derive(Default)]
pub struct Firmware {
    /// Recorded client votes.
    pub votes: Model,
    /// Incoming responses.
    pub replies: VecDeque<Vec<u8>>,
    /// Rejection to return for the next request.
    pub reject: Option<Rejection>,
    /// Refuse this many outgoing attempts for lack of space.
    pub busy: usize,
    /// Withhold acknowledgements.
    pub silent: bool,
    /// Simulate surprise removal.
    pub gone: bool,
}
impl Firmware {
    /// Respond to one GLINK payload.
    pub fn respond(&mut self, data: &[u8]) -> Option<Vec<u8>> {
        let request = Request::decode(data)?;
        let error = self.reject.take();
        if error.is_none() {
            self.votes
                .apply(request.set, request.resource, &request.fields)
                .ok()?;
        }
        (!self.silent).then(|| reply(request.version, request.id, error))
    }
}
impl Packet for Firmware {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        if let Some(reply) = self.respond(data) {
            self.replies.push_back(reply);
        }
        Ok(true)
    }
    fn try_recv(&mut self, data: &mut [u8]) -> Result<Option<usize>, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        let Some(r) = self.replies.front() else {
            return Ok(None);
        };
        let n = r.len();
        data.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(r);
        self.replies.pop_front();
        Ok(Some(n))
    }
}
