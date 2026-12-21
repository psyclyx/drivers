//! Trusty virtual IPC endpoint. Operates on a simulated bus through
//! a supplied secure memory ID resolver, sharing split ring consumption
//! and suppression logic with the other virtio backends.
use super::{KickPolicy, QueueInfo, QueueState, VirtioModel};
use hw::BusAddr;
use sim::Bus;
use std::collections::{BTreeMap, VecDeque};
use trusty_ipc::{self as wire, Control, Header, Object, Response};
use virtio::{Features, ring::layout::SplitLayout};
/// One virtual IPC device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Virtual device notify token.
    pub notify: u32,
    /// RX and TX notify IDs.
    pub rings: [u32; 2],
    /// Queue depths.
    pub sizes: [u16; 2],
    /// Alignment of the used rings.
    pub align: u32,
    /// Advertised virtio features.
    pub features: u32,
    /// Maximum message frame.
    pub size: u32,
    /// Advertised service node name.
    pub name: [u8; 32],
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            notify: 110,
            rings: [123, 124],
            sizes: [8, 4],
            align: 4096,
            features: Features::RING_EVENT_IDX.low32(),
            size: 4096,
            name: [0; 32],
        }
    }
}
/// Build a resource table independently of the driver's parser.
pub fn table(devices: &[ModelConfig]) -> Vec<u8> {
    let mut b = vec![0u8; 16 + devices.len() * 4];
    b[0] = 1;
    b[4..8].copy_from_slice(&(devices.len() as u32).to_le_bytes());
    for (i, cfg) in devices.iter().enumerate() {
        let base = b.len() as u32;
        b[16 + 4 * i..20 + 4 * i].copy_from_slice(&base.to_le_bytes());
        for data in [3, 13, cfg.notify, cfg.features, 0, 40, 0x200] {
            b.extend_from_slice(&data.to_le_bytes());
        }
        for j in 0..2 {
            for data in [0, cfg.align, u32::from(cfg.sizes[j]), cfg.rings[j], 0] {
                b.extend_from_slice(&data.to_le_bytes());
            }
        }
        b.extend_from_slice(&cfg.size.to_le_bytes());
        b.extend_from_slice(&4096u32.to_le_bytes());
        b.extend_from_slice(&cfg.name);
    }
    b
}
/// Controlled peer behaviour.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject the next connection.
    Reject(u32),
    /// Acknowledge the next request on the ring but send no reply.
    Drop,
    /// Report an impossible used length.
    Length,
    /// Corrupt the current RX descriptor ID.
    BadId,
    /// Suppress consumption until released.
    Pause(bool),
    /// Provide a data reply instead of echoing.
    Reply(Vec<u8>),
}
/// A frame observed by the service.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    /// User payload.
    pub bytes: Vec<u8>,
    /// TIPC addresses and lengths.
    pub header: Header,
    /// Shared attachments.
    pub objects: Vec<Object>,
}
/// A service that acknowledges connections, echoes data and releases grants.
pub struct Backend {
    cfg: ModelConfig,
    queues: [QueueState; 2],
    events: VecDeque<Injection>,
    out: VecDeque<Vec<u8>>,
    remotes: BTreeMap<u32, u32>,
    event_idx: bool,
    pause: bool,
    /// Host-to-device data frames, in order.
    pub frames: Vec<Frame>,
    /// Address and service name in connection order.
    pub connections: Vec<(u32, Vec<u8>)>,
    /// Captured buffer IDs, to check FF-A and legacy addressing.
    pub handles: Vec<u64>,
    /// True after START until STOP.
    pub running: bool,
}
impl Backend {
    /// Attach one peer without touching the virtual bus.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            queues: Default::default(),
            events: VecDeque::new(),
            out: VecDeque::new(),
            remotes: BTreeMap::new(),
            event_idx: false,
            pause: false,
            frames: Vec::new(),
            connections: Vec::new(),
            handles: Vec::new(),
            running: false,
        }
    }
    /// Active configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Queue a fault, data response or flow-control change.
    pub fn inject(&mut self, x: Injection) {
        match x {
            Injection::Pause(value) => self.pause = value,
            other => self.events.push_back(other),
        }
    }
    /// Queue a raw frame for the next RX pass.
    pub fn enqueue(&mut self, data: Vec<u8>) {
        self.out.push_back(data);
    }
    /// Queue a control message.
    pub fn control(&mut self, c: Control<'_>) {
        let mut b = [0; wire::MAX_CONTROL];
        let n = c.write(&mut b).unwrap();
        self.message(wire::CTRL, wire::CTRL, &b[..n], &[]);
    }
    /// Queue application bytes and trailing shared objects.
    pub fn message(&mut self, src: u32, dst: u32, data: &[u8], objects: &[Object]) {
        let mut b = Header::new(src, dst, data.len(), objects.len())
            .unwrap()
            .bytes()
            .to_vec();
        b.extend_from_slice(data);
        for o in objects {
            b.extend_from_slice(&o.bytes());
        }
        self.enqueue(b);
    }
    /// Resolve the published queue handles, then announce GO_ONLINE.
    pub fn start(
        &mut self,
        bus: &Bus,
        table: BusAddr,
        index: u32,
        resolve: impl Fn(u64) -> BusAddr,
    ) {
        let base = table.offset(u64::from(
            bus.read_u32_le(table.offset(16 + 4 * u64::from(index))),
        ));
        assert_eq!(bus.read_u32_le(base.offset(8)), self.cfg.notify);
        assert_eq!(bus.read_u32_le(base.offset(24)) & 0xff, 7);
        let negotiated = bus.read_u32_le(base.offset(16));
        assert_eq!(negotiated & !self.cfg.features, 0);
        self.event_idx = negotiated & Features::RING_EVENT_IDX.low32() != 0;
        for (j, q) in self.queues.iter_mut().enumerate() {
            let off = base.offset(28 + 20 * j as u64);
            let id = u64::from(bus.read_u32_le(off))
                | (u64::from(bus.read_u32_le(off.offset(16))) << 32);
            let addr = resolve(id);
            let size = self.cfg.sizes[j];
            let lay = SplitLayout::new(size, self.cfg.align as usize);
            q.reset_ring(size);
            q.info = QueueInfo {
                size,
                desc: addr.0,
                driver: addr.0 + lay.avail as u64,
                device: addr.0 + lay.used as u64,
                enabled: true,
                ..QueueInfo::default()
            };
            self.handles.push(id);
        }
        self.running = true;
        self.control(Control::Online);
    }
    /// Release the service state for a stopped table.
    pub fn stop(&mut self) {
        self.running = false;
        self.out.clear();
        self.remotes.clear();
    }
    fn command(&mut self, h: Header, b: &[u8]) {
        match Control::read(b).unwrap() {
            Control::Connect(name) => {
                self.connections.push((h.src, name.to_vec()));
                let status = if let Some(&Injection::Reject(code)) = self.events.front() {
                    self.events.pop_front();
                    code
                } else {
                    0
                };
                let remote = 0x10000 + self.connections.len() as u32;
                if status == 0 {
                    self.remotes.insert(h.src, remote);
                }
                self.control(Control::Response(Response {
                    target: h.src,
                    status,
                    remote,
                    max_size: self.cfg.size - 16,
                    max_count: 4,
                }));
            }
            Control::Disconnect(target) => {
                if target != 0 {
                    assert_eq!(self.remotes.remove(&h.src), Some(target));
                }
            }
            _ => panic!("unexpected command"),
        }
    }
    fn handle(&mut self, b: &[u8]) {
        if self.events.front() == Some(&Injection::Drop) {
            self.events.pop_front();
            return;
        }
        let h = Header::read(b[..16].try_into().unwrap(), b.len()).unwrap();
        if h.dst == wire::CTRL {
            self.command(h, &b[16..]);
            return;
        }
        assert_eq!(self.remotes.get(&h.src), Some(&h.dst));
        let end = 16 + h.payload().unwrap();
        let mut objects = Vec::new();
        for chunk in b[end..].as_chunks::<24>().0 {
            let object = Object::read(chunk);
            objects.push(object);
            self.control(Control::Release(object.id));
        }
        let bytes = b[16..end].to_vec();
        if matches!(self.events.front(), Some(Injection::Reply(_))) {
            if let Some(Injection::Reply(reply)) = self.events.pop_front() {
                self.message(h.dst, h.src, &reply, &[]);
            }
        } else {
            self.message(h.dst, h.src, &bytes, &[]);
        }
        self.frames.push(Frame {
            bytes,
            header: h,
            objects,
        });
    }
    /// Consume host TX and fill as many RX descriptors as are available.
    /// Returns whether the ring requested an interrupt.
    pub fn process(&mut self, bus: &mut Bus, resolve: impl Fn(u64) -> BusAddr) -> bool {
        if !self.running || self.pause {
            return false;
        }
        let mut irq = false;
        for qi in [1, 0] {
            for _ in 0..self.cfg.sizes[qi] {
                if qi == 0 && self.out.is_empty() {
                    break;
                }
                let Some(chain) = VirtioModel::fetch_split(bus, &self.queues[qi], 0) else {
                    break;
                };
                let &[(id, len, writes)] = chain.bufs.as_slice() else {
                    panic!("expected one shared object")
                };
                self.handles.push(id);
                let addr = resolve(id);
                let mut head = chain.id;
                let mut done = 0;
                if qi == 1 {
                    assert!(!writes);
                    let mut b = vec![0; len as usize];
                    bus.read(addr, &mut b);
                    self.handle(&b);
                } else {
                    assert!(writes);
                    let b = self.out.pop_front().unwrap();
                    assert!(b.len() <= len as usize);
                    bus.write(addr, &b);
                    done = b.len() as u32;
                    match self.events.front() {
                        Some(Injection::Length) => {
                            done = u32::MAX;
                            self.events.pop_front();
                        }
                        Some(Injection::BadId) => {
                            head = self.cfg.sizes[qi] + 1;
                            self.events.pop_front();
                        }
                        _ => {}
                    }
                }
                let q = &mut self.queues[qi];
                q.last_avail_idx = q.last_avail_idx.wrapping_add(1);
                irq |= VirtioModel::publish_split(
                    bus,
                    q,
                    head,
                    done,
                    KickPolicy::Notify,
                    self.event_idx,
                );
            }
        }
        irq
    }
}

use core::cell::RefCell;
use sim::Sim;
use smccc::{Monitor, Registers};
use trusty_smc_model::{Conduit, Model};
/// Connect a set of TIPC devices to the real Trusty driver's simulated
/// SMCCC conduit. The firmware model supplies the ID-to-physical map.
pub struct Bridge<'a, M> {
    s: &'a Sim<Model>,
    conduit: Conduit<'a, M>,
    devices: &'a [RefCell<Backend>],
    kicks: usize,
}
impl<'a, M> Bridge<'a, M> {
    /// Populate the resource table before handing the conduit to Trusty.
    pub fn new(s: &'a Sim<Model>, view: M, devices: &'a [RefCell<Backend>]) -> Self {
        let cfg: Vec<_> = devices.iter().map(|peer| peer.borrow().config()).collect();
        s.with_device(|model, _| model.table = table(&cfg));
        Self {
            s,
            conduit: Conduit::new(s, view),
            devices,
            kicks: 0,
        }
    }
}
fn resolve(model: &Model, id: u64) -> BusAddr {
    model.physical(trusty::Id(id)).expect("handle is mapped")
}
impl Backend {
    /// Service data queued independently of a host kick.
    pub fn tick(&mut self, s: &Sim<Model>) -> bool {
        s.with_device(|m, cx| self.process(cx, |id| resolve(m, id)))
    }
}
impl<M: hw::Mmio> Monitor for Bridge<'_, M> {
    type Error = hw::Kind;
    fn invoke(&mut self, regs: Registers) -> Result<Registers, Self::Error> {
        let result = self.conduit.invoke(regs)?;
        self.s.with_device(|model, cx| {
            for (i, cell) in self.devices.iter().enumerate() {
                let mut backend = cell.borrow_mut();
                let Some(addr) = model.active else {
                    if backend.running {
                        backend.stop();
                    }
                    continue;
                };
                let base = addr.offset(u64::from(cx.read_u32_le(addr.offset(16 + 4 * i as u64))));
                if cx.read_u32_le(base.offset(24)) & 4 == 0 {
                    continue;
                }
                let first = !backend.running;
                if first {
                    backend.start(cx, addr, i as u32, |id| resolve(model, id));
                }
                let mut submit = first;
                for &(dev, ring) in &model.kicks[self.kicks..] {
                    if dev == backend.cfg.notify {
                        assert!(backend.cfg.rings.contains(&ring));
                        submit = true;
                    }
                }
                if submit {
                    backend.process(cx, |id| resolve(model, id));
                }
            }
            self.kicks = model.kicks.len();
        });
        Ok(result)
    }
}
