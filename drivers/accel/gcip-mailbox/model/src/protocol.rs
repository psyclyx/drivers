//! Firmware-side packet decoding. No host queue helpers are used.
use super::{BusAddr, Check, Ctx, Model, Opcode, Operation, Port, Seen, Segment};
use gcip::{
    extra,
    kci::{self, Status},
    uci,
};
use hw::ByteSource;

pub(super) fn response(r: kci::Response) -> Vec<u8> {
    let mut b = vec![0; 16];
    b[..8].copy_from_slice(&r.sequence.to_le_bytes());
    b[8..10].copy_from_slice(&r.code.to_le_bytes());
    b[10..12].copy_from_slice(&r.argument.to_le_bytes());
    b[12..16].copy_from_slice(&r.value.to_le_bytes());
    b
}

impl Model {
    pub(super) fn process(&mut self, cx: &mut Ctx, raw: Vec<u8>) -> Check<()> {
        let result = match self.cfg.port {
            Port::DspKci | Port::TpuKci => self.control(cx, raw)?,
            Port::Uci | Port::Iif => self.uci(cx, raw)?,
            Port::Vii => Some(self.vii(raw)?),
        };
        if let Some(mut packet) = result {
            if core::mem::take(&mut self.faults.sequence) {
                packet[0] ^= 1;
            }
            if !self.cfg.port.control() && core::mem::take(&mut self.faults.client) {
                packet[if self.dsp() { 8 } else { 12 }] ^= 1;
            }
            if self.faults.hold {
                self.held.push_back(packet);
            } else {
                self.ready.push_back(packet);
            }
        }
        Ok(())
    }
    fn control(&mut self, cx: &mut Ctx, raw: Vec<u8>) -> Check<Option<Vec<u8>>> {
        let sequence = raw.u64_at(0);
        let opcode = Opcode::from_raw(raw.u16_at(8)).ok_or("unknown KCI opcode")?;
        if sequence == 0
            || (sequence >> 63 != 0) != (opcode == Opcode::ReverseAck)
            || raw[10..16] != [0; 6]
        {
            return Err("invalid KCI envelope");
        }
        let addr = BusAddr(raw.u64_at(16));
        let size = raw.u32_at(24);
        let flags = raw.u32_at(28);
        let mut data = Vec::new();
        let input = match opcode {
            Opcode::Properties => 256,
            Opcode::Mitigation => 32,
            Opcode::Allocate | Opcode::Release | Opcode::Link | Opcode::Unlink => 64,
            Opcode::Open if addr.0 != 0 => 8,
            _ => 0,
        };
        if input != 0 {
            if size != input {
                return Err("KCI detail size mismatch");
            }
            self.grant(addr, input as usize)?;
            data.resize(input as usize, 0);
            cx.read(addr, &mut data);
        }
        let reject = self.faults.reject.filter(|(op, _)| *op == opcode);
        let (code, value) = if let Some((_, code)) = reject {
            self.faults.reject = None;
            (code, 0)
        } else {
            let (status, value) =
                self.execute(cx, opcode, Segment::new(addr, size), flags, &data)?;
            (status as u16, value)
        };
        let client = match opcode {
            Opcode::Allocate | Opcode::Release | Opcode::Link | Opcode::Unlink => data.u32_at(0),
            _ => 0,
        };
        self.commands.push(Seen {
            operation: Operation::Control(opcode),
            sequence,
            client,
            raw,
            data,
        });
        Ok((opcode != Opcode::ReverseAck).then(|| {
            response(kci::Response {
                sequence,
                code,
                argument: 0,
                value,
            })
        }))
    }
    fn execute(
        &mut self,
        cx: &mut Ctx,
        op: Opcode,
        seg: Segment,
        flags: u32,
        data: &[u8],
    ) -> Check<(Status, u32)> {
        let addr = seg.addr;
        let size = seg.len;
        let mut value = 0;
        let status = match op {
            Opcode::Exchange => {
                if size != 56 {
                    return Err("exchange size mismatch");
                }
                self.grant(addr, 56)?;
                cx.write_u64_le(addr, self.cfg.info.timestamp);
                cx.write_u32_le(addr.offset(8), self.cfg.info.flavor);
                cx.write_u32_le(addr.offset(12), self.cfg.info.change);
                Status::Ok
            }
            Opcode::Usage => {
                if size != 4096 || !(2..=3).contains(&flags) {
                    return Err("usage shape mismatch");
                }
                self.grant(addr, 4096)?;
                for (i, v) in [0x0c | (flags << 16), 1, 24, 6, 0, 400_000]
                    .into_iter()
                    .enumerate()
                {
                    cx.write_u32_le(addr.offset(4 * i as u64), v);
                }
                Status::Ok
            }
            Opcode::Allocate => self.allocate(data)?,
            Opcode::Release => {
                let id = data.u32_at(0);
                if self.links.contains_key(&id) {
                    Status::Precondition
                } else if self.clients.remove(&id).is_some() {
                    Status::Ok
                } else {
                    Status::NotFound
                }
            }
            Opcode::Link | Opcode::Unlink => self.offload(op, data),
            Opcode::Open => {
                if !data.is_empty() && data.u32_at(4) >> 1 != flags {
                    return Err("inconsistent mailbox mask");
                }
                self.open |= flags;
                Status::Ok
            }
            Opcode::Close => {
                self.open &= !flags;
                Status::Ok
            }
            Opcode::Log | Opcode::Trace | Opcode::HardwareTrace => {
                self.grant(addr, size as usize)?;
                self.telemetry.insert(op as u16, seg);
                Status::Ok
            }
            Opcode::Tracing => {
                value = flags;
                Status::Ok
            }
            Opcode::Mitigation if data.u32_at(0) != 1 => Status::InvalidArgument,
            Opcode::Shutdown => {
                self.clients.clear();
                self.links.clear();
                self.open = 0;
                self.telemetry.clear();
                Status::Ok
            }
            Opcode::Mitigation
            | Opcode::ReverseAck
            | Opcode::Frequency
            | Opcode::Thermal
            | Opcode::Throttling
            | Opcode::BusControl
            | Opcode::Properties => Status::Ok,
            _ => Status::Unimplemented,
        };
        Ok((status, value))
    }
    fn allocate(&mut self, data: &[u8]) -> Check<Status> {
        let id = data.u32_at(0);
        if (data[4] != 0) != self.dsp()
            || data[6] > 1
            || data[7] > u8::from(!self.dsp())
            || data[8..].iter().any(|v| *v != 0)
        {
            return Err("invalid client allocation");
        }
        if self.clients.contains_key(&id) {
            return Ok(Status::AlreadyExists);
        }
        if self.clients.values().any(|v| *v == data[5]) {
            return Ok(Status::ResourceExhausted);
        }
        self.clients.insert(id, data[5]);
        Ok(Status::Ok)
    }
    fn offload(&mut self, op: Opcode, data: &[u8]) -> Status {
        let client = data.u32_at(0);
        let peer = data.u32_at(4);
        if !self.clients.contains_key(&client) {
            return Status::NotFound;
        }
        if op == Opcode::Link {
            if self.links.contains_key(&client) {
                return Status::AlreadyExists;
            }
            self.links.insert(client, peer);
        } else {
            if self.links.get(&client) != Some(&peer) {
                return Status::NotFound;
            }
            self.links.remove(&client);
        }
        Status::Ok
    }
    fn uci(&mut self, cx: &mut Ctx, raw: Vec<u8>) -> Check<Option<Vec<u8>>> {
        let kind = uci::Kind::from_raw(raw[12]).ok_or("invalid UCI class")?;
        let sequence = u64::from(raw.u32_at(0));
        let client = raw.u32_at(8);
        let extra = BusAddr(u64::from(raw.u32_at(4)));
        let len = usize::from(raw.u16_at(14));
        if (self.cfg.port == Port::Iif) != (sequence == 0)
            || raw[13] != 0
            || ((extra.0 == 0) != (len == 0))
        {
            return Err("invalid UCI envelope");
        }
        if self.cfg.port == Port::Iif && kind != uci::Kind::Unblock {
            return Err("client operation on simplex port");
        }
        let mut data = vec![0; len];
        if len > 0 {
            self.grant(extra, len)?;
            cx.read(extra, &mut data);
            extra::View::parse(&data).map_err(|_| "malformed UCI object")?;
        }
        self.commands.push(Seen {
            operation: Operation::Uci(kind),
            sequence,
            client,
            raw,
            data,
        });
        if kind == uci::Kind::Unblock {
            return Ok(None);
        }
        let result = self.results.pop_front().unwrap_or_default();
        let mut b = vec![0; 32];
        b[..8].copy_from_slice(&sequence.to_le_bytes());
        b[8..12].copy_from_slice(&client.to_le_bytes());
        b[12..14].copy_from_slice(&result.status.to_le_bytes());
        b[16..].copy_from_slice(&result.opaque);
        Ok(Some(b))
    }
    fn vii(&mut self, raw: Vec<u8>) -> Check<Vec<u8>> {
        let sequence = raw.u64_at(0);
        let client = raw.u32_at(40);
        if sequence == 0
            || raw[10] >= 12
            || raw[11..16] != [0; 5]
            || raw.u64_at(32) != 0
            || raw[46] > 1
            || raw[47] != 0
        {
            return Err("invalid VII envelope");
        }
        self.commands.push(Seen {
            operation: Operation::Vii(raw.u16_at(8)),
            sequence,
            client,
            raw,
            data: Vec::new(),
        });
        let result = self.results.pop_front().unwrap_or_default();
        let mut b = vec![0; 24];
        b[..8].copy_from_slice(&sequence.to_le_bytes());
        b[8..10].copy_from_slice(&result.status.to_le_bytes());
        b[10] = result.cluster.to_le_bytes()[0];
        b[12..16].copy_from_slice(&client.to_le_bytes());
        b[16..].copy_from_slice(&result.value.to_le_bytes());
        Ok(b)
    }
}
