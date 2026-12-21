//! Firmware side of one transmit session.
use apr::{
    Header, Packet,
    status::{BAD_PARAM, HANDLE, NEED_MORE, UNEXPECTED, UNSUPPORTED},
};
use hw::{BusAddr, ByteSource};
use q6::{
    Id,
    lsm::{Layout, Session, opcode as op},
    memory::Region,
};
use qcom_apr_model::service::Response;
use sim::Ctx;
use std::collections::{BTreeMap, VecDeque};
fn need(check: bool) -> Result<(), u32> {
    if check { Ok(()) } else { Err(BAD_PARAM) }
}
pub(super) fn route(h: Header) -> Result<Session, u32> {
    need(h.source.service == apr::service::LSM)?;
    let memory = matches!(h.opcode, op::MAP | op::UNMAP);
    let s = if memory {
        need(h.source.port == 0)?;
        Session::new(u8::try_from(h.destination.port).map_err(|_| BAD_PARAM)?)
    } else {
        need(
            h.destination.port
                == if h.opcode == op::ADD {
                    0
                } else {
                    h.source.port
                },
        )?;
        Session::from_port(h.source.port)
    }
    .map_err(|_| BAD_PARAM)?;
    need(h.token as u16 == s.token(0, memory) as u16)?;
    Ok(s)
}
/// One block supplied by a synthetic microphone.
#[derive(Debug, Clone, Default)]
pub struct Audio {
    /// Sample bytes.
    pub bytes: Vec<u8>,
    /// Space preceding samples in the submitted DMA block.
    pub offset: u32,
    /// Optional timestamp and flags.
    pub time: Option<(u64, u32)>,
    /// Firmware completion status.
    pub status: u32,
}
/// Session state independent of the host controller.
#[derive(Default)]
pub struct Remote {
    /// Number of stages, zero while closed.
    pub stages: u8,
    /// Legacy wakeup application.
    pub legacy: bool,
    /// Detection engine started.
    pub active: bool,
    /// Detection delivered and awaiting end-of-buffer.
    pub detected: bool,
    registered: Option<(u32, Vec<u8>)>,
    mapped: BTreeMap<u32, Region>,
    parameters: BTreeMap<(u32, u16, u32), Vec<u8>>,
    pub(super) audio: VecDeque<Audio>,
}
impl Remote {
    /// Value last written by a module parameter command.
    pub fn parameter(&self, id: Id) -> Option<&[u8]> {
        self.parameters
            .get(&(id.module, id.instance, id.parameter))
            .map(Vec::as_slice)
    }
    /// Current wakeup model bytes.
    pub fn model(&self) -> Option<&[u8]> {
        self.registered.as_ref().map(|(_, data)| data.as_slice())
    }
    /// Number of mapped windows.
    pub fn mapped(&self) -> usize {
        self.mapped.len()
    }
    /// No remaining active resources.
    pub fn clean(&self) -> bool {
        self.stages == 0 && !self.active && self.mapped.is_empty() && self.registered.is_none()
    }
    fn area(&self, header: &[u8], bytes: u32) -> Result<(u32, Region), u32> {
        need(header.len() >= 12)?;
        let handle = header.u32_at(8);
        let data = Region {
            address: header.u64_at(0),
            bytes,
        };
        let mapping = self.mapped.get(&handle).ok_or(HANDLE)?;
        need(mapping.contains(data) && data.address.is_multiple_of(32))?;
        Ok((handle, data))
    }
    fn load(&self, cx: &Ctx, header: &[u8], size: u32) -> Result<(u32, Vec<u8>), u32> {
        let (handle, data) = self.area(header, size)?;
        let mut bytes = vec![0; data.bytes as usize];
        cx.read(BusAddr(data.address), &mut bytes);
        Ok((handle, bytes))
    }
    fn set(&mut self, cx: &Ctx, op: u32, b: &[u8]) -> Result<(), u32> {
        need(b.len() >= 16)?;
        let (layout, header, size) = match op {
            op::SET => (Layout::V1, &b[4..16], b.u32_at(0)),
            op::SET_V2 => (Layout::V2, &b[4..16], b.u32_at(0)),
            _ => (Layout::V3, &b[..12], b.u32_at(12)),
        };
        let external;
        let mut records = if header == [0; 12] {
            need(b.len() - 16 == size as usize)?;
            &b[16..]
        } else {
            need(b.len() == 16)?;
            external = self.load(cx, header, size)?.1;
            &external[..]
        };
        layout.validate(records).map_err(|_| BAD_PARAM)?;
        while !records.is_empty() {
            let (p, tail) = layout.parse(records).map_err(|_| BAD_PARAM)?;
            let id = p.id;
            self.parameters
                .insert((id.module, id.instance, id.parameter), p.data.to_vec());
            records = tail;
        }
        Ok(())
    }
    fn get(&self, op: u32, b: &[u8]) -> Result<Response, u32> {
        let (layout, reply) = if op == op::GET_V3 {
            (Layout::V3, op::GET_V3_RSP)
        } else {
            (Layout::V2, op::GET_V2_RSP)
        };
        need(b.len() == 12 + layout.bytes() && b[..12] == [0; 12])?;
        let instance = if layout == Layout::V3 {
            b.u16_at(16)
        } else {
            0
        };
        let id = Id {
            module: b.u32_at(12),
            instance,
            parameter: b.u32_at(b.len() - 8),
        };
        let Some(data) = self.parameter(id) else {
            return Ok(Response::Service(reply, HANDLE.to_le_bytes().to_vec()));
        };
        if data.len() > b.u32_at(b.len() - 4) as usize {
            return Err(NEED_MORE);
        }
        let mut response = vec![0; 4 + layout.bytes()];
        layout
            .prefix(id, data.len() as u32, &mut response[4..])
            .map_err(|_| BAD_PARAM)?;
        response.extend_from_slice(data);
        Ok(Response::Service(reply, response))
    }
    fn read(&mut self, cx: &mut Ctx, b: &[u8]) -> Result<Response, u32> {
        need(self.active && self.detected && b.len() == 16)?;
        let (_, area) = self.area(b, b.u32_at(12))?;
        let frame = self.audio.pop_front().unwrap_or_else(|| Audio {
            bytes: vec![0x33; area.bytes as usize],
            ..Audio::default()
        });
        need(
            frame.offset <= area.bytes && frame.bytes.len() <= (area.bytes - frame.offset) as usize,
        )?;
        if !frame.bytes.is_empty() {
            cx.write(
                BusAddr(area.address + u64::from(frame.offset)),
                &frame.bytes,
            );
        }
        let mut body = frame.status.to_le_bytes().to_vec();
        body.extend_from_slice(&b[..12]);
        body.extend_from_slice(&(frame.bytes.len() as u32).to_le_bytes());
        body.extend_from_slice(&frame.offset.to_le_bytes());
        if let Some((timestamp, flags)) = frame.time {
            body.extend_from_slice(&timestamp.to_le_bytes());
            body.extend_from_slice(&flags.to_le_bytes());
        }
        Ok(Response::Transfer(op::READ_DONE, body))
    }
    pub(super) fn execute(
        &mut self,
        cx: &mut Ctx,
        p: Packet<'_>,
        next: &mut u32,
        topologies: &mut Vec<u8>,
    ) -> Result<Response, u32> {
        let op = p.header.opcode;
        let b = p.payload;
        match op {
            op::MAP => {
                need(b.len() == 20 && b.u32_at(0) == 0x0001_0003 && b.u32_at(4) == 0)?;
                let region = Region {
                    address: b.u64_at(8),
                    bytes: b.u32_at(16),
                };
                region.check().map_err(|_| BAD_PARAM)?;
                let handle = *next;
                *next = next.wrapping_add(1).max(1);
                self.mapped.insert(handle, region);
                return Ok(Response::Service(op::MAPPED, handle.to_le_bytes().to_vec()));
            }
            op::UNMAP => {
                need(b.len() == 4)?;
                let handle = b.u32_at(0);
                need(self.registered.as_ref().is_none_or(|(id, _)| *id != handle))?;
                self.mapped.remove(&handle).ok_or(HANDLE)?;
            }
            op::ADD => {
                need(b.len() == 16)?;
                *topologies = self.load(cx, b, b.u32_at(12))?.1;
            }
            op::OPEN | op::OPEN_V2 | op::OPEN_V3 => {
                need(self.stages == 0)?;
                let stages = match op {
                    op::OPEN => {
                        need(b.len() == 8 && b.u32_at(0) == 2 && b.u32_at(4) == 16_000)?;
                        1
                    }
                    op::OPEN_V2 => {
                        need(b.len() == 4)?;
                        1
                    }
                    _ => {
                        need(b.len() >= 4)?;
                        let n = b.u32_at(0);
                        need((1..=2).contains(&n) && b.len() == 4 + 8 * n as usize)?;
                        for i in 0..n as usize {
                            need(b.u32_at(8 + 8 * i) <= 1)?;
                        }
                        n as u8
                    }
                };
                self.legacy = op == op::OPEN;
                self.stages = stages;
            }
            _ if self.stages == 0 => return Err(UNEXPECTED),
            op::CLOSE => {
                need(b.is_empty() && !self.active && self.registered.is_none())?;
                self.stages = 0;
                self.legacy = false;
                self.parameters.clear();
                self.audio.clear();
            }
            op::START => {
                need(b.is_empty() && !self.active)?;
                self.active = true;
            }
            op::STOP => {
                need(b.is_empty() && self.active)?;
                self.active = false;
                self.detected = false;
            }
            op::END_BUFFER => {
                need(b.is_empty() && self.active)?;
                self.detected = false;
            }
            op::REGISTER => {
                need(self.legacy && self.registered.is_none() && b.len() == 16)?;
                self.registered = Some(self.load(cx, &b[4..], b.u32_at(0))?);
            }
            op::DEREGISTER => {
                need(b.is_empty() && self.registered.is_some())?;
                self.registered = None;
            }
            op::SET | op::SET_V2 | op::SET_V3 => self.set(cx, op, b)?,
            op::GET_V2 | op::GET_V3 => return self.get(op, b),
            op::READ => return self.read(cx, b),
            _ => return Err(UNSUPPORTED),
        }
        Ok(Response::Done)
    }
}
