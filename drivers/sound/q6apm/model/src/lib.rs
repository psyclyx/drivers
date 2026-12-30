//! AudioReach process and resource managers of a simulated audio DSP.
//! The model reads the wire format with its own parser and touches host
//! memory only through live map handles. It rejects a use of unmapped
//! memory and an unmap of memory that a graph still uses.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use audioreach::{apm, data, module, param, prm};
use gpr::{Header, Packet as Frame};
use hw::{BusAddr, Kind};
use ipc::Packet;
use qcom_gpr_model::service::{self, Peer, Response};
pub use qcom_gpr_model::service::{Fault, Request};
use sim::{Ctx, Device, Sim, Width};
use std::collections::{BTreeMap, VecDeque};
/// General failure status.
pub const FAILED: u32 = 1;
/// Malformed request or wrong handle.
pub const PARAMETER: u32 = 2;
/// Unknown command or parameter.
pub const UNSUPPORTED: u32 = 3;
type Reply<T> = Result<T, u32>;
/// Firmware start-up and transport behavior.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Transport sequencing.
    pub link: service::ModelConfig,
    /// Readiness queries answered with "not ready".
    pub starting: usize,
}
/// Remote state of a sub-graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Modules exist.
    Open,
    /// Ready for buffers.
    Prepared,
    /// Processing.
    Started,
    /// Halted.
    Stopped,
}
/// One module instance.
#[derive(Clone, Debug)]
pub struct Instance {
    /// Module kind.
    pub module: u32,
    /// Owning sub-graph.
    pub sub_graph: u32,
    /// Last value of every parameter.
    pub parameters: BTreeMap<u32, Vec<u8>>,
    queue: VecDeque<(Header, Lent)>,
    ring: Option<Ring>,
    events: BTreeMap<u32, (Header, Vec<u32>)>,
}
#[derive(Clone, Copy, Debug)]
struct Lent {
    address: u64,
    map: u32,
    bytes: u32,
    timestamp: u64,
    flags: u32,
    write: bool,
}
#[derive(Clone, Copy, Debug)]
struct Ring {
    address: u64,
    bytes: u32,
    map: u32,
    position: u64,
    position_map: u32,
    cursor: u32,
    counter: u32,
}
/// Simulated DSP with inspectable graphs, maps, votes and sample data.
pub struct Model {
    /// Transport and fault injection.
    pub peer: Peer,
    starting: usize,
    next: u32,
    /// Map handle to regions.
    pub maps: BTreeMap<u32, Vec<(u64, u32)>>,
    /// Sub-graph phases.
    pub graphs: BTreeMap<u32, Phase>,
    /// Module instances of all open graphs.
    pub instances: BTreeMap<u32, Instance>,
    /// Active clocks and their frequency in hertz.
    pub clocks: BTreeMap<u32, u32>,
    /// Active hardware cores.
    pub cores: Vec<u32>,
    /// The host holds the DSP out of its sleep state.
    pub awake: bool,
    /// Samples taken by playback endpoints.
    pub output: Vec<u8>,
    /// Samples for capture endpoints. Silence follows.
    pub input: VecDeque<u8>,
    /// Timestamps and flags of consumed periods.
    pub marks: Vec<(u64, u32)>,
}
struct Reader<'a>(&'a [u8]);
impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Reply<&'a [u8]> {
        let (head, tail) = self.0.split_at_checked(n).ok_or(PARAMETER)?;
        self.0 = tail;
        Ok(head)
    }
    fn word(&mut self) -> Reply<u32> {
        let b = self.take(4)?.first_chunk().ok_or(PARAMETER)?;
        Ok(u32::from_le_bytes(*b))
    }
    fn wide(&mut self) -> Reply<u64> {
        Ok(u64::from(self.word()?) | u64::from(self.word()?) << 32)
    }
    /// Command header, then `(instance, parameter, value)` records. A
    /// record starts on eight bytes and only the last may lack padding.
    fn parameters(mut self) -> Reply<Vec<(u32, u32, &'a [u8])>> {
        self.command()?;
        let mut out = Vec::new();
        while !self.0.is_empty() {
            let (instance, id) = (self.word()?, self.word()?);
            let size = self.word()? as usize;
            if self.word()? != 0 {
                return Err(PARAMETER);
            }
            out.push((instance, id, self.take(size)?));
            let pad = (size.next_multiple_of(8) - size).min(self.0.len());
            self.take(pad)?;
        }
        Ok(out)
    }
    fn command(&mut self) -> Reply<()> {
        // `fetch` has resolved an out-of-band payload.
        if (self.word()?, self.word()?, self.word()?) != (0, 0, 0) {
            return Err(PARAMETER);
        }
        if self.word()? as usize != self.0.len() {
            return Err(PARAMETER);
        }
        Ok(())
    }
}
fn bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}
impl Model {
    /// A booting DSP.
    pub fn new(config: ModelConfig) -> Self {
        Self {
            peer: Peer::new(config.link),
            starting: config.starting,
            next: 1,
            maps: BTreeMap::new(),
            graphs: BTreeMap::new(),
            instances: BTreeMap::new(),
            clocks: BTreeMap::new(),
            cores: Vec::new(),
            awake: false,
            output: Vec::new(),
            input: VecDeque::new(),
            marks: Vec::new(),
        }
    }
    /// Restart the DSP on a new transport.
    pub fn reset(&mut self) {
        *self = Self::new(ModelConfig::default());
    }
    /// Last raw value of a module parameter.
    pub fn parameter(&self, instance: u32, id: u32) -> Option<&[u8]> {
        self.instances
            .get(&instance)?
            .parameters
            .get(&id)
            .map(Vec::as_slice)
    }
    /// Process one packet on a caller-provided bus.
    pub fn send(&mut self, cx: &mut Ctx, packet: &[u8]) -> Result<bool, Kind> {
        let mut peer = core::mem::take(&mut self.peer);
        let mut late = Vec::new();
        let result = peer.send(packet, |frame| self.execute(cx, &frame, &mut late));
        for (header, body) in late {
            peer.push(&service::packet(header, &body));
        }
        self.peer = peer;
        result
    }
    /// Adapter for a transport model that returns one reply per packet.
    pub fn exchange(&mut self, cx: &mut Ctx, packet: &[u8]) -> Option<Vec<u8>> {
        self.send(cx, packet).ok()?.then(|| self.peer.pop())?
    }
    fn mapped(&self, map: u32, address: u64, n: u32) -> Reply<BusAddr> {
        let inside = self.maps.get(&map).is_some_and(|regions| {
            regions.iter().any(|&(base, len)| {
                n != 0 && address >= base && address + u64::from(n) <= base + u64::from(len)
            })
        });
        inside.then_some(BusAddr(address)).ok_or(PARAMETER)
    }
    fn users(&self, map: u32) -> bool {
        self.instances.values().any(|i| {
            i.queue.iter().any(|(_, b)| b.map == map)
                || i.ring
                    .is_some_and(|r| r.map == map || r.position_map == map)
        })
    }
    fn capture(&mut self, n: usize) -> Vec<u8> {
        (0..n)
            .map(|_| self.input.pop_front().unwrap_or(0))
            .collect()
    }
    fn execute(
        &mut self,
        cx: &mut Ctx,
        frame: &Frame<'_>,
        late: &mut Vec<(Header, Vec<u8>)>,
    ) -> Reply<Response> {
        let (h, b) = (frame.header, frame.payload);
        match h.opcode {
            apm::APM_CMD_GET_SPF_STATE => {
                let ready = self.starting == 0;
                self.starting = self.starting.saturating_sub(1);
                Ok(Response::Service(
                    apm::APM_CMD_RSP_GET_SPF_STATE,
                    bytes(&[u32::from(ready)]),
                ))
            }
            apm::APM_CMD_CLOSE_ALL => {
                self.graphs.clear();
                self.instances.clear();
                Ok(Response::Done)
            }
            apm::APM_CMD_GRAPH_OPEN => {
                let b = self.fetch(cx, b)?;
                self.open(&b)
            }
            apm::APM_CMD_GRAPH_PREPARE
            | apm::APM_CMD_GRAPH_START
            | apm::APM_CMD_GRAPH_STOP
            | apm::APM_CMD_GRAPH_CLOSE
            | apm::APM_CMD_GRAPH_FLUSH => self.manage(cx, h.opcode, b, late),
            apm::APM_CMD_SET_CFG => {
                let b = self.fetch(cx, b)?;
                self.configure(&b)
            }
            apm::APM_CMD_SHARED_MEM_MAP_REGIONS => self.map(b),
            apm::APM_CMD_SHARED_MEM_UNMAP_REGIONS => {
                let map = Reader(b).word()?;
                if self.users(map) {
                    return Err(FAILED);
                }
                self.maps.remove(&map).ok_or(PARAMETER)?;
                Ok(Response::Done)
            }
            apm::APM_CMD_REGISTER_MODULE_EVENTS => self.subscribe(h, b),
            prm::PRM_CMD_REQUEST_HW_RSC | prm::PRM_CMD_RELEASE_HW_RSC => {
                if h.destination.port != module::PRM {
                    return Err(UNSUPPORTED);
                }
                self.vote(h.opcode == prm::PRM_CMD_REQUEST_HW_RSC, b)
            }
            data::DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2
            | data::DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2 => self.buffer(cx, h, b, late),
            data::DATA_CMD_WR_SH_MEM_EP_EOS => {
                self.endpoint(h.destination.port, param::id::WR_SHARED_MEM_EP)?;
                self.drain(cx, h.destination.port, late)?;
                Ok(Response::Transfer(
                    data::DATA_CMD_RSP_WR_SH_MEM_EP_EOS_RENDERED,
                    bytes(&[h.destination.port, 0]),
                ))
            }
            data::DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT => {
                let instance = self.endpoint(h.destination.port, param::id::WR_SHARED_MEM_EP)?;
                instance
                    .parameters
                    .insert(param::key::MEDIA_FORMAT, b.to_vec());
                Ok(Response::Done)
            }
            _ => Err(UNSUPPORTED),
        }
    }
    /// Parameters of a command as if they had come with it.
    fn fetch(&self, cx: &mut Ctx, b: &[u8]) -> Reply<Vec<u8>> {
        let mut r = Reader(b);
        let (address, map, len) = (r.wide()?, r.word()?, r.word()?);
        if map == 0 {
            return Ok(b.to_vec());
        }
        if !r.0.is_empty() || !address.is_multiple_of(8) {
            return Err(PARAMETER);
        }
        let mut data = vec![0; len as usize];
        cx.read(self.mapped(map, address, len)?, &mut data);
        Ok([bytes(&[0, 0, 0, len]), data].concat())
    }
    fn endpoint(&mut self, instance: u32, module: u32) -> Reply<&mut Instance> {
        self.instances
            .get_mut(&instance)
            .filter(|i| i.module == module)
            .ok_or(PARAMETER)
    }
    fn open(&mut self, b: &[u8]) -> Reply<Response> {
        let parameters = Reader(b).parameters()?;
        let find = |id: u32| {
            parameters
                .iter()
                .find(|(m, p, _)| *m == module::APM && *p == id)
                .map(|(_, _, v)| Reader(v))
                .ok_or(PARAMETER)
        };
        let mut config = find(0x0800_1001)?;
        for _ in 0..config.word()? {
            let id = config.word()?;
            for _ in 0..config.word()? {
                config.word()?;
                let size = config.word()? as usize;
                config.take(size)?;
            }
            if self.graphs.contains_key(&id) {
                return Err(PARAMETER);
            }
            self.graphs.insert(id, Phase::Open);
        }
        let mut list = find(0x0800_1002)?;
        for _ in 0..list.word()? {
            let (sub_graph, _) = (list.word()?, list.word()?);
            for _ in 0..list.word()? {
                let (module, instance) = (list.word()?, list.word()?);
                self.instances.insert(
                    instance,
                    Instance {
                        module,
                        sub_graph,
                        parameters: BTreeMap::new(),
                        queue: VecDeque::new(),
                        ring: None,
                        events: BTreeMap::new(),
                    },
                );
            }
        }
        Ok(Response::Done)
    }
    fn manage(
        &mut self,
        cx: &mut Ctx,
        op: u32,
        b: &[u8],
        late: &mut Vec<(Header, Vec<u8>)>,
    ) -> Reply<Response> {
        let parameters = Reader(b).parameters()?;
        let &[(module::APM, apm::APM_PARAM_ID_SUB_GRAPH_LIST, list)] = parameters.as_slice() else {
            return Err(PARAMETER);
        };
        let mut list = Reader(list);
        let ids = (0..list.word()?)
            .map(|_| list.word())
            .collect::<Reply<Vec<_>>>()?;
        let allowed: &[Phase] = match op {
            apm::APM_CMD_GRAPH_PREPARE => &[Phase::Open, Phase::Stopped],
            apm::APM_CMD_GRAPH_START => &[Phase::Prepared],
            apm::APM_CMD_GRAPH_STOP => &[Phase::Started],
            apm::APM_CMD_GRAPH_FLUSH => &[Phase::Prepared, Phase::Stopped],
            _ => &[Phase::Open, Phase::Prepared, Phase::Stopped],
        };
        if !ids
            .iter()
            .all(|id| self.graphs.get(id).is_some_and(|p| allowed.contains(p)))
        {
            return Err(FAILED);
        }
        let members: Vec<u32> = self
            .instances
            .iter()
            .filter(|(_, i)| ids.contains(&i.sub_graph))
            .map(|(id, _)| *id)
            .collect();
        for id in ids {
            let next = match op {
                apm::APM_CMD_GRAPH_PREPARE => Phase::Prepared,
                apm::APM_CMD_GRAPH_START => Phase::Started,
                apm::APM_CMD_GRAPH_STOP => Phase::Stopped,
                apm::APM_CMD_GRAPH_FLUSH => continue,
                _ => {
                    self.graphs.remove(&id);
                    continue;
                }
            };
            self.graphs.insert(id, next);
        }
        for id in members {
            match op {
                apm::APM_CMD_GRAPH_START => self.drain(cx, id, late)?,
                apm::APM_CMD_GRAPH_CLOSE => {
                    self.instances.remove(&id);
                }
                apm::APM_CMD_GRAPH_FLUSH => {
                    let queue = self
                        .instances
                        .get_mut(&id)
                        .map(|i| core::mem::take(&mut i.queue))
                        .unwrap_or_default();
                    // The endpoint hands unprocessed buffers back.
                    late.extend(queue.into_iter().map(|(h, b)| done(h, b, FAILED, 0, 0)));
                }
                _ => {}
            }
        }
        Ok(Response::Done)
    }
    fn configure(&mut self, b: &[u8]) -> Reply<Response> {
        for (instance, id, value) in Reader(b).parameters()? {
            let ring = if id == param::key::SH_MEM_PULL_PUSH_MODE_CFG {
                let mut r = Reader(value);
                let (address, bytes, map) = (r.wide()?, r.word()?, r.word()?);
                let (position, position_map) = (r.wide()?, r.word()?);
                self.mapped(map, address, bytes)?;
                self.mapped(position_map, position, data::POSITION_BYTES as u32)?;
                Some(Ring {
                    address,
                    bytes,
                    map,
                    position,
                    position_map,
                    cursor: 0,
                    counter: 0,
                })
            } else {
                None
            };
            let i = self.instances.get_mut(&instance).ok_or(PARAMETER)?;
            i.ring = ring.or(i.ring);
            i.parameters.insert(id, value.to_vec());
        }
        Ok(Response::Done)
    }
    fn map(&mut self, b: &[u8]) -> Reply<Response> {
        let mut r = Reader(b);
        let head = r.word()?;
        if head & 0xffff != u32::from(apm::SHMEM8_4K) {
            return Err(PARAMETER);
        }
        r.word()?;
        let regions = (0..head >> 16)
            .map(|_| Ok((r.wide()?, r.word()?)))
            .collect::<Reply<Vec<_>>>()?;
        if regions.is_empty() || !r.0.is_empty() {
            return Err(PARAMETER);
        }
        let handle = self.next;
        self.next += 1;
        self.maps.insert(handle, regions);
        Ok(Response::Service(
            apm::APM_CMD_RSP_SHARED_MEM_MAP_REGIONS,
            bytes(&[handle]),
        ))
    }
    fn subscribe(&mut self, h: Header, b: &[u8]) -> Reply<Response> {
        let mut r = Reader(b);
        r.command()?;
        let (instance, event, enable) = (r.word()?, r.word()?, r.word()?);
        r.word()?;
        let size = r.word()?;
        r.word()?;
        if size as usize != r.0.len() || h.destination.port != instance {
            return Err(PARAMETER);
        }
        let config = (0..size / 4).map(|_| r.word()).collect::<Reply<Vec<_>>>()?;
        let i = self.instances.get_mut(&instance).ok_or(PARAMETER)?;
        if enable == 0 {
            i.events.remove(&event);
        } else {
            i.events.insert(event, (h, config));
        }
        Ok(Response::Done)
    }
    fn vote(&mut self, enable: bool, b: &[u8]) -> Reply<Response> {
        let mut key = 0;
        let mut status = 0;
        for (instance, id, value) in Reader(b).parameters()? {
            if instance != module::PRM {
                return Err(PARAMETER);
            }
            key = id;
            let mut r = Reader(value);
            match id {
                prm::PARAM_ID_RSC_AUDIO_HW_CLK => {
                    for _ in 0..r.word()? {
                        let id = r.word()?;
                        if enable {
                            self.clocks.insert(id, r.word()?);
                            r.wide()?;
                        } else if self.clocks.remove(&id).is_none() {
                            status = PARAMETER;
                        }
                    }
                }
                prm::PARAM_ID_RSC_HW_CORE => {
                    let core = r.word()?;
                    if enable {
                        self.cores.push(core);
                    } else if let Some(i) = self.cores.iter().position(|c| *c == core) {
                        self.cores.remove(i);
                    } else {
                        status = PARAMETER;
                    }
                }
                prm::PARAM_ID_RSC_CPU_LPR => {
                    r.word()?;
                    self.awake = enable;
                }
                prm::PARAM_ID_RSC_HW_CODEC_REG_INFO => {}
                _ => status = UNSUPPORTED,
            }
        }
        let op = if enable {
            prm::PRM_CMD_RSP_REQUEST_HW_RSC
        } else {
            prm::PRM_CMD_RSP_RELEASE_HW_RSC
        };
        Ok(Response::Service(op, bytes(&[key, status])))
    }
    fn buffer(
        &mut self,
        cx: &mut Ctx,
        h: Header,
        b: &[u8],
        late: &mut Vec<(Header, Vec<u8>)>,
    ) -> Reply<Response> {
        let mut r = Reader(b);
        let write = h.opcode == data::DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2;
        let mut lent = Lent {
            address: r.wide()?,
            map: r.word()?,
            bytes: r.word()?,
            timestamp: 0,
            flags: 0,
            write,
        };
        if write {
            lent.timestamp = r.wide()?;
            lent.flags = r.word()?;
        }
        self.mapped(lent.map, lent.address, lent.bytes)?;
        let kind = if write {
            param::id::WR_SHARED_MEM_EP
        } else {
            param::id::RD_SHARED_MEM_EP
        };
        let instance = self.endpoint(h.destination.port, kind)?;
        let graph = instance.sub_graph;
        instance.queue.push_back((h, lent));
        match self.graphs.get(&graph) {
            Some(Phase::Started) => {
                // One answer in place, so that faults hit this command.
                let mut own = Vec::new();
                self.drain(cx, h.destination.port, &mut own)?;
                let (last, body) = own.pop().ok_or(FAILED)?;
                late.append(&mut own);
                Ok(Response::Transfer(last.opcode, body))
            }
            Some(Phase::Prepared) => Ok(Response::Silent),
            _ => Err(FAILED),
        }
    }
    /// Process all queued periods of one endpoint.
    fn drain(
        &mut self,
        cx: &mut Ctx,
        instance: u32,
        late: &mut Vec<(Header, Vec<u8>)>,
    ) -> Reply<()> {
        let queue = self
            .instances
            .get_mut(&instance)
            .map(|i| core::mem::take(&mut i.queue))
            .ok_or(PARAMETER)?;
        for (h, b) in queue {
            let address = self.mapped(b.map, b.address, b.bytes)?;
            if b.write {
                let mut samples = vec![0; b.bytes as usize];
                cx.read(address, &mut samples);
                self.output.extend(samples);
                self.marks.push((b.timestamp, b.flags));
            } else {
                let samples = self.capture(b.bytes as usize);
                cx.write(address, &samples);
            }
            late.push(done(h, b, 0, b.bytes, cx.now().as_nanos() / 1000));
        }
        Ok(())
    }
    /// Move a started ring by `n` bytes, publish the position and raise
    /// the watermark events in between.
    ///
    /// # Panics
    ///
    /// If the instance has no ring or its graph does not run.
    pub fn advance(&mut self, cx: &mut Ctx, instance: u32, n: u32, micros: u64) {
        let i = &self.instances[&instance];
        assert_eq!(self.graphs[&i.sub_graph], Phase::Started);
        let mut ring = i.ring.expect("ring");
        let pull = i.module == param::id::SH_MEM_PULL_MODE;
        let base = self.mapped(ring.map, ring.address, ring.bytes).unwrap();
        let position = self.mapped(ring.position_map, ring.position, 16).unwrap();
        let mut left = n;
        cx.write_u32_le(position, 0);
        while left > 0 {
            let step = left.min(ring.bytes - ring.cursor);
            let at = base.offset(u64::from(ring.cursor));
            if pull {
                let mut samples = vec![0; step as usize];
                cx.read(at, &mut samples);
                self.output.extend(samples);
            } else {
                let samples = self.capture(step as usize);
                cx.write(at, &samples);
            }
            let end = ring.cursor + step;
            let event = apm::EVENT_ID_SH_MEM_PULL_PUSH_MODE_WATERMARK;
            if let Some((h, levels)) = self.instances[&instance].events.get(&event) {
                for level in &levels[1..] {
                    if ring.cursor < *level && *level <= end {
                        let body = bytes(&[event, 4, *level]);
                        self.peer
                            .push(&service::event(*h, apm::APM_EVENT_MODULE_TO_CLIENT, &body));
                    }
                }
            }
            ring.cursor = end % ring.bytes;
            left -= step;
        }
        ring.counter = ring.counter.wrapping_add(1).max(1);
        cx.write_u32_le(position.offset(4), ring.cursor);
        cx.write_u64_le(position.offset(8), micros);
        cx.write_u32_le(position, ring.counter);
        self.instances.get_mut(&instance).unwrap().ring = Some(ring);
    }
}
fn done(h: Header, b: Lent, status: u32, n: u32, micros: u64) -> (Header, Vec<u8>) {
    let (low, high) = (b.address as u32, (b.address >> 32) as u32);
    if b.write {
        let body = bytes(&[low, high, b.map, status, 0, 0, 0, 0]);
        let op = data::DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2;
        (h.response(op), body)
    } else {
        let body = bytes(&[
            status,
            low,
            high,
            b.map,
            n,
            0,
            micros as u32,
            (micros >> 32) as u32,
            1 << 31,
            1,
            0,
            0,
            0,
            0,
            0,
        ]);
        let op = data::DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2;
        (h.response(op), body)
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, width: Width) -> u64 {
        width.mask()
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
    fn irq_asserted(&self) -> bool {
        self.peer.ready()
    }
}
/// A packet endpoint backed by one simulator and its DMA bus.
pub struct Port<'a>(pub &'a Sim<Model>);
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        self.0.with_device(|m, cx| m.send(cx, data))
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.0.with_device(|m, _| m.peer.receive(b))
    }
}
