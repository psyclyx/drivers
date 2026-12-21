//! Synthetic direct service and Android report producer. Decode requests
//! independently and publish the nonzero event counter last.
use super::invalid;
use ::protobuf::{Message, Value};
use hw::Kind;
use qcom_see::{
    Suid,
    direct::{Format, Id, Method, Reply, Token},
};

/// Accepted direct-channel descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Descriptor {
    /// Remote channel handle.
    pub handle: u32,
    /// Registered descriptor.
    pub fd: i32,
    /// Shared byte count.
    pub bytes: u32,
    /// Hub output type.
    pub format: Format,
    /// Host processor.
    pub processor: u32,
}
/// Accepted request and Android token, when applicable.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Request {
    /// Full stream identity.
    pub id: Id,
    /// Client-selected sensor metadata.
    pub token: Option<Token>,
    /// Sensor-specific message number.
    pub message: u32,
    /// Standard request payload.
    pub payload: Vec<u8>,
}
fn id(m: Message<'_>) -> ::protobuf::Result<Id> {
    let uid = m.required(1)?.message()?;
    Ok(Id {
        suid: Suid {
            low: uid.required(1)?.fixed64()?,
            high: uid.required(2)?.fixed64()?,
        },
        calibrated: m.get(2).map(Value::boolean).transpose()?.unwrap_or(true),
        resampled: m.get(3).map(Value::boolean).transpose()?.unwrap_or(true),
    })
}
fn token(m: Message<'_>) -> ::protobuf::Result<Token> {
    Ok(Token {
        handle: m.required(1)?.fixed32()?.cast_signed(),
        kind: m.required(2)?.fixed32()?.cast_signed(),
    })
}
fn setup(m: Message<'_>) -> ::protobuf::Result<Request> {
    let standard = m.required(3)?.message()?;
    Ok(Request {
        id: id(m.required(2)?.message()?)?,
        token: m.get(4).map(|v| token(v.message()?)).transpose()?,
        message: m.required(1)?.fixed32()?,
        payload: standard
            .get(2)
            .map(Value::bytes)
            .transpose()?
            .unwrap_or_default()
            .to_vec(),
    })
}
fn descriptor(m: Message<'_>) -> ::protobuf::Result<Descriptor> {
    let shared = m.required(1)?.message()?;
    let format = match m.required(2)?.uint32()? {
        0 => Format::Structured,
        1 => Format::Generic,
        _ => return Err(::protobuf::Error::Type),
    };
    Ok(Descriptor {
        handle: 79,
        fd: shared.required(1)?.fixed32()?.cast_signed(),
        bytes: shared.required(2)?.fixed32()?,
        format,
        processor: m.get(3).map(Value::uint32).transpose()?.unwrap_or(1),
    })
}
/// One descriptor, independently active streams and one sequence space.
#[derive(Default)]
pub struct Model {
    /// Current descriptor.
    pub channel: Option<Descriptor>,
    /// Accepted streams.
    pub streams: Vec<Request>,
    /// Configured offset, in hub ticks.
    pub offset: i64,
    /// Reject the next command before committing.
    pub reject: Option<u32>,
    /// Sequence of the last emitted sample.
    pub counter: u32,
    /// Next physical record position.
    pub slot: usize,
}
impl Model {
    /// Process one complete application-level service call.
    pub fn call(&mut self, method: Method, input: &[u8]) -> Result<Reply, Kind> {
        if let Some(code) = self.reject.take() {
            return Ok(Reply::Rejected(code));
        }
        let message = Message::parse(input).map_err(invalid)?;
        match (self.channel, method) {
            (None, Method::Create) => {
                let info = descriptor(message).map_err(invalid)?;
                if info.fd <= 0
                    || info.bytes == 0
                    || info.format == Format::Structured && info.bytes < 104
                {
                    return Ok(Reply::Rejected(1));
                }
                self.channel = Some(info);
                self.offset = 0;
                self.counter = 0;
                self.slot = 0;
                Ok(Reply::Created(info.handle))
            }
            (Some(d), Method::Delete(handle))
                if d.handle == handle && input.is_empty() && self.streams.is_empty() =>
            {
                self.channel = None;
                Ok(Reply::Accepted)
            }
            (Some(d), Method::Configure(handle)) if d.handle == handle => {
                match (message.get(100), message.get(101), message.get(102)) {
                    (Some(s), None, None) => {
                        let stream = setup(s.message().map_err(invalid)?).map_err(invalid)?;
                        if stream.token.is_some() != (d.format == Format::Structured) {
                            return Ok(Reply::Rejected(2));
                        }
                        if self.streams.iter().any(|old| {
                            old.id != stream.id
                                && old.token.map(|t| t.handle) == stream.token.map(|t| t.handle)
                        }) {
                            return Ok(Reply::Rejected(3));
                        }
                        self.streams.retain(|r| r.id != stream.id);
                        self.streams.push(stream);
                    }
                    (None, Some(r), None) => {
                        let key = r
                            .message()
                            .and_then(|m| id(m.required(1)?.message()?))
                            .map_err(invalid)?;
                        let Some(index) = self.streams.iter().position(|s| s.id == key) else {
                            return Ok(Reply::Rejected(4));
                        };
                        self.streams.remove(index);
                    }
                    (None, None, Some(t)) => {
                        self.offset = t
                            .message()
                            .and_then(|m| m.required(1)?.fixed64())
                            .map_err(invalid)?
                            .cast_signed();
                    }
                    _ => return Err(Kind::Invalid),
                }
                Ok(Reply::Accepted)
            }
            _ => Ok(Reply::Rejected(5)),
        }
    }

    /// Emit one event into firmware-visible storage. The caller supplies
    /// the final clock conversion, including any tick-domain offset.
    pub fn sample(
        &mut self,
        memory: &mut [u8],
        stream: Id,
        timestamp_ns: i64,
        data: &[u8],
    ) -> Result<u32, Kind> {
        let channel = self.channel.ok_or(Kind::Invalid)?;
        let token = self
            .streams
            .iter()
            .find(|r| r.id == stream)
            .and_then(|r| r.token)
            .ok_or(Kind::Invalid)?;
        let count = channel.bytes as usize / 104;
        if data.len() > 64 || self.slot >= count || memory.len() < channel.bytes as usize {
            return Err(Kind::Invalid);
        }
        let at = self.slot * 104;
        let event = &mut memory[at..at + 104];
        event.fill(0);
        event[..4].copy_from_slice(&104u32.to_le_bytes());
        event[4..8].copy_from_slice(&token.handle.to_le_bytes());
        event[8..12].copy_from_slice(&token.kind.to_le_bytes());
        event[16..24].copy_from_slice(&timestamp_ns.to_le_bytes());
        event[24..24 + data.len()].copy_from_slice(data);
        self.counter = self.counter.wrapping_add(1).max(1);
        event[12..16].copy_from_slice(&self.counter.to_le_bytes());
        self.slot = (self.slot + 1) % count;
        Ok(self.counter)
    }
}
