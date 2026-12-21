//! Service-side envelope parsing and generation.
use crate::{Kind, ModelConfig, Protocol, Result, invalid, wire};
use ::protobuf::{Message, Value, Writer};
use qmi::{Builder, Header, Message as Qmi, Status};

pub(super) fn protobuf(
    f: impl FnOnce(&mut Writer<'_>) -> ::protobuf::Result<()>,
) -> Result<Vec<u8>> {
    let mut data = vec![0; wire::JUMBO_BYTES + 128];
    let mut w = Writer::new(&mut data);
    f(&mut w).map_err(invalid)?;
    Ok(w.finish().to_vec())
}
#[derive(Clone, Copy)]
pub(super) enum Frame<'a> {
    Connect,
    Disconnect,
    Command {
        header: Option<Header>,
        payload: &'a [u8],
        jumbo: bool,
    },
    Version(Option<Header>),
}
pub(super) fn decode(cfg: ModelConfig, data: &[u8]) -> Result<Frame<'_>> {
    if let Protocol::Qmi { .. } = cfg.protocol {
        let m = Qmi::parse(data).map_err(invalid)?;
        if m.header.kind != qmi::Kind::Request {
            return Err(Kind::Invalid);
        }
        if m.header.id == wire::VERSION {
            if m.bytes(0x10).map_err(invalid)? != [0, 0] {
                return Err(Kind::Invalid);
            }
            return Ok(Frame::Version(Some(m.header)));
        }
        if m.header.id != wire::COMMAND {
            return Err(Kind::Invalid);
        }
        m.validate(&[1], &[0x10]).map_err(invalid)?;
        let bytes = m.bytes(1).map_err(invalid)?;
        let Some((n, payload)) = bytes.split_at_checked(2) else {
            return Err(Kind::Invalid);
        };
        if payload.len() > wire::MAX_REQUEST
            || payload.len() != usize::from(u16::from_le_bytes([n[0], n[1]]))
        {
            return Err(Kind::Invalid);
        }
        let jumbo = match m.get(0x10).map_err(invalid)? {
            None | Some([0]) => false,
            Some([1]) => true,
            _ => return Err(Kind::Invalid),
        };
        return Ok(Frame::Command {
            header: Some(m.header),
            payload,
            jumbo,
        });
    }
    let msg = Message::parse(data).map_err(invalid)?;
    let f = msg.fields().next().ok_or(Kind::Invalid)?;
    let body = f.value.message().map_err(invalid)?;
    let handle = || body.required(1).and_then(Value::fixed32).map_err(invalid);
    match f.number {
        1 => Ok(Frame::Connect),
        2 if u64::from(handle()?) == cfg.client => Ok(Frame::Disconnect),
        3 if u64::from(handle()?) == cfg.client => Ok(Frame::Command {
            header: None,
            payload: body.required(2).and_then(Value::bytes).map_err(invalid)?,
            jumbo: false,
        }),
        4 if cfg.protocol == Protocol::Ipc => Ok(Frame::Version(None)),
        _ => Err(Kind::Invalid),
    }
}
fn counted(w: &mut Builder<'_>, tag: u8, payload: &[u8]) -> qmi::Result<()> {
    let n = u16::try_from(payload.len()).map_err(|_| qmi::Error::Length)?;
    let bytes = w.reserve(tag, payload.len() + 2)?;
    bytes[..2].copy_from_slice(&n.to_le_bytes());
    bytes[2..].copy_from_slice(payload);
    Ok(())
}
fn response(
    header: Header,
    f: impl FnOnce(&mut Builder<'_>) -> qmi::Result<()>,
) -> Result<Vec<u8>> {
    let mut buf = vec![0; wire::JUMBO_BYTES];
    let mut w = Builder::new(&mut buf, header).map_err(invalid)?;
    f(&mut w).map_err(invalid)?;
    let n = w.finish().map_err(invalid)?;
    buf.truncate(n);
    Ok(buf)
}
pub(super) fn encode(
    cfg: ModelConfig,
    frame: Frame<'_>,
    status: Status,
    result: u32,
) -> Result<Vec<u8>> {
    match frame {
        Frame::Connect => protobuf(|w| {
            w.message(0x40, |w| {
                w.fixed32(1, cfg.client as u32)?;
                if let Some((a, b)) = cfg.limits {
                    w.fixed32(2, a)?;
                    w.fixed32(3, b)?;
                }
                Ok(())
            })
        }),
        Frame::Version(header) => {
            let v = protobuf(|w| {
                w.uint(1, 1)?;
                w.uint(2, 7)?;
                w.uint(3, 2)?;
                w.uint(4, 3)?;
                w.uint(5, 1)?;
                w.uint(6, 4)
            })?;
            if let Some(h) = header {
                response(h.response(), |w| counted(w, 0x10, &v))
            } else {
                protobuf(|w| w.message(0x43, |w| w.bytes(1, &v)))
            }
        }
        Frame::Command {
            header: Some(h), ..
        } => response(h.response(), |w| {
            w.status(status)?;
            if status.is_ok() {
                w.u64(0x10, cfg.client)?;
                w.u32(0x11, result)?;
            }
            Ok(())
        }),
        Frame::Command { header: None, .. } => protobuf(|w| {
            w.message(0x41, |w| {
                w.fixed32(1, cfg.client as u32)?;
                w.uint(2, u64::from(result))
            })
        }),
        Frame::Disconnect => Err(Kind::Invalid),
    }
}
pub(super) fn indication(cfg: ModelConfig, jumbo: bool, data: &[u8]) -> Result<Vec<u8>> {
    if cfg.protocol.direct() {
        protobuf(|w| {
            w.message(0x42, |w| {
                w.fixed32(1, cfg.client as u32)?;
                w.bytes(2, data)
            })
        })
    } else {
        let id = if data.len() <= wire::MAX_REPORT {
            wire::REPORT
        } else if jumbo && data.len() <= wire::MAX_JUMBO {
            wire::JUMBO
        } else {
            return Err(Kind::Invalid);
        };
        response(Header::indication(id), |w| {
            w.u64(1, cfg.client)?;
            counted(w, 2, data)
        })
    }
}
