//! RPM service framing, little-endian dwords throughout.
//! linux: rpm-smd.c rpm_message_header_v0/v1 and msm_rpm_get_error_from_ack.
//! Also drivers/soc/qcom/smd-rpm.c qcom_smd_rpm_callback.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use rpm::{Resource, Set, Value, Vote};
const REQUEST: u32 = u32::from_le_bytes(*b"req\0");
const MESSAGE: u32 = u32::from_le_bytes(*b"msg#");
const ERROR: u32 = u32::from_le_bytes(*b"err\0");
const BAD: Error = Error::Device(Fault::Reply);
const LENGTH: Error = Error::Invalid(Invalid::Buffer);
/// Linux MAX_ERR_BUFFER_SIZE.
pub const ACK_BYTES: usize = 128;
/// Firmware header format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// Original service and message header.
    V0,
    /// Packed request and response.
    V1,
}

impl Version {
    /// Decode the optional firmware version word. No word selects v0.
    pub const fn from_tag(tag: Option<u64>) -> Result<Self> {
        match tag {
            None | Some(0) => Ok(Self::V0),
            Some(0x3172_6576) => Ok(Self::V1),
            Some(other) => Err(Error::Unsupported(Unsupported::Format(other))),
        }
    }
    /// Size of request header in bytes.
    pub const fn header(self) -> usize {
        match self {
            Self::V0 => 28,
            Self::V1 => 16,
        }
    }
}
/// Message IDs zero and one are reserved locally.
pub const fn next(id: u32) -> u32 {
    if id < 2 || id == u32::MAX { 2 } else { id + 1 }
}
/// Check resource and field lengths without editing the destination.
pub fn size(version: Version, r: Resource, fields: &[Vote]) -> Result<usize> {
    if version == Version::V1 && r.id > 0xfff {
        return Err(Error::Invalid(Invalid::Resource));
    }
    if fields.is_empty() {
        return Err(Error::Invalid(Invalid::Fields));
    }
    let mut n = version.header();
    for (i, field) in fields.iter().enumerate() {
        if fields[..i].iter().any(|v| v.key == field.key) {
            return Err(Error::Invalid(Invalid::Fields));
        }
        n += 8 + field.value.bytes();
        if n > u16::MAX as usize {
            return Err(LENGTH);
        }
    }
    Ok(n)
}
fn put(data: &mut [u8], at: usize, value: u32) {
    data[at..at + 4].copy_from_slice(&value.to_le_bytes());
}
/// Encode one request, returning the number of bytes to queue. Validation
/// is atomic with respect to the caller's buffer.
pub fn encode(
    version: Version,
    id: u32,
    set: Set,
    r: Resource,
    fields: &[Vote],
    out: &mut [u8],
) -> Result<usize> {
    if id < 2 {
        return Err(Error::Invalid(Invalid::Id));
    }
    let n = size(version, r, fields)?;
    if n > out.len() {
        return Err(LENGTH);
    }
    let data = (n - version.header()) as u32;
    match version {
        Version::V0 => {
            put(out, 0, REQUEST);
            put(out, 4, n as u32 - 8);
            put(out, 8, id);
            put(out, 12, set as u32);
            put(out, 16, r.kind);
            put(out, 20, r.id);
            put(out, 24, data);
        }
        Version::V1 => {
            put(out, 0, 0x0100_0000 | (n as u32 - 4));
            put(out, 4, id);
            put(out, 8, r.kind);
            put(out, 12, (set as u32) << 28 | r.id << 16 | data);
        }
    }
    let mut i = version.header();
    for field in fields {
        put(out, i, field.key);
        put(out, i + 4, field.value.bytes() as u32);
        i += 8;
        match field.value {
            Value::Release => (),
            Value::Word(v) => put(out, i, v),
            Value::Wide(v) => out[i..i + 8].copy_from_slice(&v.to_le_bytes()),
        }
        i += field.value.bytes();
    }
    Ok(n)
}
/// Firmware rejection details.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rejection {
    /// Firmware has no such resource.
    Missing,
    /// Numeric v1 NACK.
    Code(u32),
    /// Other v0 error string.
    Other,
}

/// Decoded firmware response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ack {
    /// Message sequence number.
    pub id: u32,
    /// Negative response if present.
    pub rejection: Option<Rejection>,
}

fn word(data: &[u8], offset: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        data.get(offset..offset + 4)
            .ok_or(BAD)?
            .try_into()
            .map_err(|_| BAD)?,
    ))
}
impl Ack {
    /// Parse a complete response. V0 reports the ID as a key and may
    /// include a padded string error. V1 replies have a service byte.
    pub fn decode(version: Version, data: &[u8]) -> Result<Self> {
        if data.len() > ACK_BYTES || data.len() < 8 {
            return Err(BAD);
        }
        let service = word(data, 0)?;
        let n = data.len();
        let (id, rejection) = match version {
            Version::V0 => {
                if service != REQUEST || word(data, 4)? as usize != n - 8 {
                    return Err(BAD);
                }
                let mut body = &data[8..];
                let mut id = None;
                let mut rejection = None;
                while !body.is_empty() {
                    let kind = word(body, 0)?;
                    let len = word(body, 4)? as usize;
                    let rest = &body[8..];
                    let bytes = rest.get(..len).ok_or(BAD)?;
                    match kind {
                        MESSAGE if len == 4 && id.is_none() => id = Some(word(bytes, 0)?),
                        ERROR if len != 0 && rejection.is_none() => {
                            let end = bytes.iter().position(|&v| v == 0).unwrap_or(len);
                            rejection = Some(if &bytes[..end] == b"resource does not exist" {
                                Rejection::Missing
                            } else {
                                Rejection::Other
                            });
                        }
                        MESSAGE | ERROR => return Err(BAD),
                        _ => (),
                    }
                    body = rest.get(len.next_multiple_of(4)..).ok_or(BAD)?;
                }
                (id.ok_or(BAD)?, rejection)
            }
            Version::V1 => {
                if service >> 24 != 1 || service & 0xffff != n as u32 - 4 {
                    return Err(BAD);
                }
                let id = word(data, 4)?;
                match (service >> 16 & 255, n) {
                    (3, 8) => (id, None),
                    (4, 12) => (id, Some(Rejection::Code(word(data, 8)?))),
                    _ => return Err(BAD),
                }
            }
        };
        if id < 2 {
            return Err(BAD);
        }
        Ok(Self { id, rejection })
    }
}
