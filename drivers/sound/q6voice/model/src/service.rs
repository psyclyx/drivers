//! Independent state and DMA behavior of one remote host-port binding.
use super::Response;
use apr::status::{BAD_PARAM, HANDLE, UNEXPECTED, UNSUPPORTED};
use hw::{BusAddr, ByteSource};
use q6::{
    Id, Layout, Parameters,
    memory::{PAGE, Region},
    voice::{
        Area, Calibration, Exchange, Focus, Frame, Map, Packet, Service, Version, id, opcode as op,
    },
};
use sim::Ctx;
use std::collections::BTreeMap;
/// Remote voice session. The model validates packet shapes, handles,
/// route ordering, parameter records and shared memory accesses.
#[derive(Default)]
pub struct Session {
    ports: [u16; 3],
    next: u16,
    full: bool,
    attached: [bool; 2],
    dual: bool,
    committed: bool,
    enabled: bool,
    running: bool,
    standby: bool,
    mapped: BTreeMap<u32, (Region, u32)>,
    cal: BTreeMap<u32, Area>,
    params: BTreeMap<(u8, u32, u16, u32), Vec<u8>>,
    focus: Vec<u8>,
    mode: bool,
    exchange: Option<Exchange>,
    encoder_busy: bool,
    pcm: Option<u32>,
    taps: Vec<u32>,
    /// Packets delivered to the decoder, as timestamp, media ID and payload.
    pub decoded: Vec<(u32, u32, Vec<u8>)>,
    /// Injected PCM periods by tap ID.
    pub injected: Vec<(u32, Vec<u8>)>,
    /// Number of shared encoder buffers returned to firmware.
    pub consumed: usize,
}
fn need(ok: bool) -> Result<(), u32> {
    if ok { Ok(()) } else { Err(BAD_PARAM) }
}
fn port_index(service: Service) -> usize {
    usize::from(service as u8 - 9)
}
impl Session {
    /// Current dynamic service handle. Zero means closed.
    pub fn handle(&self, service: Service) -> u16 {
        self.ports[port_index(service)]
    }
    /// MVM start acknowledged.
    pub const fn running(&self) -> bool {
        self.running
    }
    /// Vocoder out-of-band mode.
    pub const fn shared(&self) -> bool {
        self.mode
    }
    /// Active MVM regions.
    pub fn mapped(&self) -> usize {
        self.mapped.len()
    }
    /// Raw access bits retained for a mapped handle.
    pub fn access(&self, h: u32) -> Option<u32> {
        self.mapped.get(&h).map(|x| x.1)
    }
    /// Active calibration tables.
    pub fn registrations(&self) -> usize {
        self.cal.len()
    }
    /// No remaining memory mappings or open sessions.
    pub fn clean(&self) -> bool {
        self.ports == [0; 3]
            && self.cal.is_empty()
            && self.mapped.is_empty()
            && !self.running
            && self.pcm.is_none()
    }
    /// Last value of one processing parameter.
    pub fn parameter(&self, svc: Service, id: Id) -> Option<&[u8]> {
        self.params
            .get(&(svc as u8, id.module, id.instance, id.parameter))
            .map(Vec::as_slice)
    }
    fn allocate(&mut self) -> u16 {
        self.next = self.next.wrapping_add(1).max(0x100);
        self.next
    }
    fn create(&mut self, service: Service, opcode: u32, b: &[u8]) -> Result<Response, u32> {
        let idx = port_index(service);
        if self.ports[idx] != 0 {
            return Err(UNEXPECTED);
        }
        match service {
            Service::Manager => {
                need(
                    matches!(opcode, op::FULL_MANAGER | op::PASSIVE_MANAGER)
                        && b.len() == 20
                        && b[19] == 0,
                )?;
                self.full = opcode == op::FULL_MANAGER;
            }
            Service::Stream => {
                need(
                    self.ports[0] != 0
                        && matches!(opcode, op::FULL_STREAM | op::PASSIVE_STREAM)
                        && self.full == (opcode == op::FULL_STREAM),
                )?;
                need(if self.full {
                    b.len() == 34 && b.u16_at(0) == 2
                } else {
                    b.len() == 20
                })?;
            }
            Service::Processor => {
                need(
                    self.ports[1] != 0
                        && matches!(opcode, op::PROCESSOR_V2 | op::PROCESSOR_V3)
                        && b.len() == 44
                        && b.u16_at(0) == 2,
                )?;
                need(
                    b.u32_at(14) == id::CAL_NETWORK_NONE
                        && matches!(b.u32_at(18), id::EC_INTERNAL | id::EC_EXTERNAL)
                        && b[24..].iter().all(|v| *v == 0),
                )?;
                self.committed = opcode == op::PROCESSOR_V2;
            }
        }
        let handle = self.allocate();
        self.ports[idx] = handle;
        Ok(Response::Opened(handle))
    }
    fn destroy(&mut self, svc: Service) -> Result<Response, u32> {
        match svc {
            Service::Manager => {
                need(self.ports[1..] == [0, 0] && self.mapped.is_empty())?;
                self.dual = false;
            }
            Service::Stream => {
                need(!self.attached[0] && self.ports[2] == 0)?;
                self.exchange = None;
                self.mode = false;
                self.encoder_busy = false;
            }
            Service::Processor => {
                need(!self.attached[1] && !self.enabled && self.pcm.is_none())?;
                self.committed = false;
            }
        }
        self.ports[port_index(svc)] = 0;
        self.params.retain(|key, _| key.0 != svc as u8);
        Ok(Response::Done)
    }
    fn manager(&mut self, cx: &mut Ctx, opcode: u32, b: &[u8]) -> Result<Response, u32> {
        match opcode {
            op::DUAL => {
                need(!self.full && b.len() == 1 && b[0] <= 1)?;
                self.dual = b[0] != 0;
            }
            op::ATTACH_STREAM | op::DETACH_STREAM | op::ATTACH_PROCESSOR | op::DETACH_PROCESSOR => {
                let i = usize::from(matches!(
                    opcode,
                    op::ATTACH_PROCESSOR | op::DETACH_PROCESSOR
                ));
                let attach = matches!(opcode, op::ATTACH_STREAM | op::ATTACH_PROCESSOR);
                need(
                    b.len() == 2
                        && b.u16_at(0) != 0
                        && b.u16_at(0) == self.ports[1 + i]
                        && self.attached[i] != attach,
                )?;
                if attach && i == 1 {
                    need(self.enabled)?;
                }
                self.attached[i] = attach;
            }
            op::START => {
                need(
                    b.is_empty()
                        && self.enabled
                        && self.committed
                        && self.attached[1]
                        && (self.attached[0] || self.dual),
                )?;
                self.running = true;
                self.standby = false;
            }
            op::STOP | op::PAUSE | op::STANDBY => {
                need(b.is_empty() && (self.running || self.standby))?;
                self.running = false;
                self.standby = opcode != op::STOP;
            }
            op::TTY | op::CAL_NETWORK | op::CAL_MEDIA | op::NETWORK | op::LISTEN | op::CANCEL => {
                need(b.len() == 4)?;
            }
            op::TIMING => need(
                b.len() == 8
                    && b.u16_at(0) <= 1
                    && [2, 4, 6].into_iter().all(|i| b.u16_at(i) < 20_000),
            )?,
            op::HD_ON | op::HD_OFF => need(b.is_empty())?,
            op::MAP => {
                need(
                    b.len() == 25
                        && b.u32_at(8) == 24
                        && b[12] == 1
                        && b.u16_at(13) == 128
                        && (1..=3).contains(&b.u32_at(15))
                        && b.u32_at(19) == 4096
                        && b[23..] == [8, 64],
                )?;
                let addr = b.u64_at(0);
                let mut table = [0; Map::SIZE];
                cx.read(BusAddr(addr), &mut table);
                let map = Map::parse(addr, &table).map_err(|_| BAD_PARAM)?;
                let handle = u32::from(self.allocate());
                self.mapped.insert(handle, (map.block, b.u32_at(15)));
                return Ok(Response::Service(
                    op::MAP_RSP,
                    handle.to_le_bytes().to_vec(),
                ));
            }
            op::UNMAP => {
                need(b.len() == 4)?;
                let h = b.u32_at(0);
                need(
                    !self.cal.values().any(|a| a.handle == h)
                        && self.pcm != Some(h)
                        && self.exchange.is_none_or(|e| e.handle != h),
                )?;
                self.mapped.remove(&h).ok_or(HANDLE)?;
            }
            _ => return Err(UNSUPPORTED),
        }
        Ok(Response::Done)
    }
    fn area(&self, h: u32, data: Region, required: u32) -> Result<Area, u32> {
        need(
            self.mapped
                .get(&h)
                .is_some_and(|&(r, bits)| r.contains(data) && bits & required == required),
        )?;
        Ok(Area { handle: h, data })
    }
    fn parse_area(&self, b: &[u8], required: u32) -> Result<Area, u32> {
        need(b.len() >= 16)?;
        self.area(
            b.u32_at(0),
            Region {
                address: b.u64_at(4),
                bytes: b.u32_at(12),
            },
            required,
        )
    }
    fn parameters(
        &mut self,
        cx: &mut Ctx,
        service: Service,
        opcode: u32,
        b: &[u8],
    ) -> Result<Response, u32> {
        let layout = if matches!(opcode, op::SET_V3 | op::UI_V2) {
            Layout::Instances
        } else {
            Layout::Legacy
        };
        let mut external = Vec::new();
        let records = if matches!(opcode, op::UI | op::UI_V2) {
            b
        } else {
            need(b.len() >= 16)?;
            if b.u32_at(0) == 0 {
                need(b.u64_at(4) == 0 && b.u32_at(12) as usize == b.len() - 16)?;
                &b[16..]
            } else {
                let a = self.parse_area(b, 1)?;
                external.resize(a.data.bytes as usize, 0);
                cx.read(BusAddr(a.data.address), &mut external);
                &external[..]
            }
        };
        need(!records.is_empty())?;
        for r in Parameters::new(layout, records) {
            let p = r.map_err(|_| BAD_PARAM)?;
            self.params.insert(
                (service as u8, p.id.module, p.id.instance, p.id.parameter),
                p.data.to_vec(),
            );
        }
        Ok(Response::Done)
    }
    fn stream(&mut self, cx: &mut Ctx, opcode: u32, b: &[u8]) -> Result<Response, u32> {
        match opcode {
            op::MEDIA => need(b.len() == 8)?,
            op::AMR | op::AMR_WB | op::CDMA | op::DTX | op::DTMF => need(b.len() == 4)?,
            op::PLAY => need(b.len() == 2)?,
            op::RECORD => need(b.len() == 14)?,
            op::END_PLAY | op::END_RECORD => need(b.is_empty())?,
            op::EXCHANGE => {
                need(b.len() == 4 && b.u32_at(0) <= 1)?;
                self.mode = b.u32_at(0) == 1;
                self.exchange = None;
                self.encoder_busy = false;
            }
            op::OOB_CONFIG => {
                need(self.mode && b.len() == 28 && b.u32_at(12) == PAGE && b.u32_at(24) == PAGE)?;
                let x = Exchange {
                    handle: b.u32_at(0),
                    encoder: b.u64_at(4),
                    decoder: b.u64_at(16),
                };
                for side in [true, false] {
                    self.area(x.handle, x.page(side), 3)?;
                }
                self.exchange = Some(x);
            }
            op::OOB_DECODER => {
                let x = self.exchange.ok_or(HANDLE)?;
                let mut bytes = [0; PAGE as usize];
                cx.read(BusAddr(x.decoder), &mut bytes);
                let p = Packet::parse(&bytes).map_err(|_| BAD_PARAM)?;
                self.decoded
                    .push((p.timestamp, p.frame.media, p.frame.bytes.to_vec()));
                return Ok(Response::Silent);
            }
            op::DECODER => {
                need(!self.mode)?;
                let p = Frame::parse(b).map_err(|_| BAD_PARAM)?;
                self.decoded.push((0, p.media, p.bytes.to_vec()));
                return Ok(Response::Silent);
            }
            op::OOB_CONSUMED => {
                need(self.mode && self.encoder_busy && b.is_empty())?;
                self.encoder_busy = false;
                self.consumed += 1;
                return Ok(Response::Silent);
            }
            _ => return Err(UNSUPPORTED),
        }
        Ok(Response::Done)
    }
    pub(crate) fn encode(&mut self, cx: &mut Ctx, packet: Packet<'_>) -> (u32, Vec<u8>) {
        if let Some(x) = self.exchange {
            assert!(!self.encoder_busy);
            let mut bytes = [0; PAGE as usize];
            let n = packet.write(&mut bytes).unwrap();
            cx.write(BusAddr(x.encoder), &bytes[..n]);
            self.encoder_busy = true;
            (op::OOB_ENCODER, Vec::new())
        } else {
            let mut body = packet.frame.media.to_le_bytes().to_vec();
            body.extend_from_slice(packet.frame.bytes);
            (op::ENCODER, body)
        }
    }
    fn pcm(&mut self, cx: &mut Ctx, b: &[u8]) -> Result<Response, u32> {
        need(b.len() == 32 && self.taps.contains(&b.u32_at(0)))?;
        let handle = self.pcm.ok_or(HANDLE)?;
        let mask = b.u32_at(4);
        need((1..=3).contains(&mask))?;
        let rate = b.u16_at(28);
        let requested = rate / 25;
        let mut reply = vec![0; 32];
        reply[..4].copy_from_slice(&b[..4]);
        reply[4] = (mask | 4) as u8;
        if mask & 1 != 0 {
            let r = Region {
                address: b.u64_at(8),
                bytes: u32::from(b.u16_at(16)),
            };
            need(r.address.is_multiple_of(128) && r.bytes.is_multiple_of(128))?;
            self.area(handle, r, 2)?;
            let n = requested.min(b.u16_at(16));
            let mut output = vec![0xc3; usize::from(n)];
            output.resize(output.len().next_multiple_of(128), 0x6d);
            cx.write(BusAddr(r.address), &output);
            reply[8..16].copy_from_slice(&b[8..16]);
            reply[24..26].copy_from_slice(&n.to_le_bytes());
        }
        if mask & 2 != 0 {
            let valid = b.u16_at(26);
            let r = Region {
                address: b.u64_at(18),
                bytes: u32::from(valid).next_multiple_of(128),
            };
            need(r.address.is_multiple_of(128))?;
            let mut data = vec![0; r.bytes as usize];
            if r.bytes > 0 {
                self.area(handle, r, 1)?;
                cx.read(BusAddr(r.address), &mut data);
                data.truncate(usize::from(valid));
            }
            self.injected.push((b.u32_at(0), data));
            reply[16..24].copy_from_slice(&b[18..26]);
        }
        reply[26..28].copy_from_slice(&requested.to_le_bytes());
        reply[28..30].copy_from_slice(&rate.to_le_bytes());
        reply[30] = 1;
        Ok(Response::Event(op::NOTIFY, reply))
    }
    fn processor(&mut self, cx: &mut Ctx, opcode: u32, b: &[u8]) -> Result<Response, u32> {
        match opcode {
            op::DEVICE_V2 | op::DEVICE_V3 => {
                need(b.len() == 18 && !self.running)?;
                self.committed = opcode == op::DEVICE_V2;
            }
            op::CHANNELS => need(b.len() == 4 && b.u16_at(2) == 1)?,
            op::COMMIT => {
                need(!self.committed && b.is_empty())?;
                self.committed = true;
            }
            op::ENABLE | op::DISABLE => {
                need(b.is_empty() && (opcode == op::DISABLE || self.committed))?;
                self.enabled = opcode == op::ENABLE;
            }
            op::STEP => need(b.len() == 8)?,
            op::PCM => {
                need(b.len() >= 18 && self.mapped.contains_key(&b.u32_at(0)))?;
                let n = b.u32_at(4) as usize;
                need((1..=2).contains(&n) && b.len() == 8 + n * 10)?;
                let access = self.access(b.u32_at(0)).ok_or(HANDLE)?;
                for tap in b[8..].as_chunks::<10>().0 {
                    let need_bits = match tap.u16_at(4) {
                        0 => 2,
                        1 => 1,
                        2 => 3,
                        _ => return Err(BAD_PARAM),
                    };
                    need(access & need_bits == need_bits)?;
                }
                self.pcm = Some(b.u32_at(0));
                self.taps = (0..n).map(|i| b.u32_at(8 + 10 * i)).collect();
            }
            op::PUSH => return self.pcm(cx, b),
            op::END_PCM => {
                self.pcm = None;
                self.taps.clear();
            }
            op::GET_FOCUS => {
                self.focus.resize(Focus::SIZE, 0);
                return Ok(Response::Service(op::FOCUS_RSP, self.focus.clone()));
            }
            op::SET_FOCUS => {
                need(b.len() == Focus::SIZE)?;
                self.focus = b.to_vec();
            }
            op::ACTIVITY_MAP => {
                let a = self.parse_area(b, 2)?;
                need(a.data.bytes >= 376)?;
                let mut report = [0; 376];
                report[0] = 1;
                report[8] = 90;
                report[16 + 90] = 200;
                cx.write(BusAddr(a.data.address), &report);
            }
            _ => return Err(UNSUPPORTED),
        }
        Ok(Response::Done)
    }
    pub(crate) fn execute(
        &mut self,
        cx: &mut Ctx,
        packet: apr::Packet<'_>,
        version: Version,
    ) -> Result<Response, u32> {
        let h = packet.header;
        let svc = Service::parse(h.destination.service).map_err(|_| UNSUPPORTED)?;
        let opcode = h.opcode;
        let b = packet.payload;
        if h.destination.port == 0 {
            if svc == Service::Manager && opcode == op::VERSION {
                need(b.is_empty())?;
                let mut name = match version {
                    Version::Legacy => b"0.0",
                    Version::V21 => b"2.1",
                    Version::V22 => b"2.2",
                    Version::V23 => b"2.3",
                    Version::V24 => b"2.4",
                }
                .to_vec();
                name.resize(31, 0);
                return Ok(Response::Service(op::VERSION_RSP, name));
            }
            return self.create(svc, opcode, b);
        }
        if self.handle(svc) != h.destination.port {
            return Err(HANDLE);
        }
        if opcode == op::DESTROY {
            return self.destroy(svc);
        }
        if svc == Service::Manager {
            return self.manager(cx, opcode, b);
        }
        if matches!(opcode, op::SET_V2 | op::SET_V3 | op::UI | op::UI_V2) {
            return self.parameters(cx, svc, opcode, b);
        }
        if opcode == op::MUTE {
            need(b.len() == 6)?;
            return Ok(Response::Done);
        }
        for kind in [
            Calibration::Stream,
            Calibration::StreamStatic,
            Calibration::Device,
            Calibration::Processor,
            Calibration::Volume,
            Calibration::Static,
            Calibration::Dynamic,
        ] {
            let (t, add) = kind.route(true);
            if t.service() != svc {
                continue;
            }
            if add == opcode {
                need(b.len() == if kind == Calibration::Device { 16 } else { 340 })?;
                let a = self.parse_area(b, 1)?;
                self.cal.insert(add, a);
                return Ok(Response::Done);
            }
            if kind.route(false).1 == opcode {
                self.cal.remove(&add).ok_or(HANDLE)?;
                return Ok(Response::Done);
            }
        }
        if svc == Service::Stream {
            self.stream(cx, opcode, b)
        } else {
            self.processor(cx, opcode, b)
        }
    }
}
