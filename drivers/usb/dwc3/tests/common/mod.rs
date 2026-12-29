//! Shared scaffolding for the scenario tests: a simulated DWC_usb3 behind
//! the driver, the configuration Linux would pick for its PCI id, the one
//! set of shortened bounds, and a small gadget function (a vendor-class
//! loopback with one bulk OUT and one bulk IN endpoint) driven the way a
//! gadget driver would.
#![allow(
    dead_code,
    unreachable_pub,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

use core::cell::Cell;
use core::time::Duration;

use dwc3::ctrl::{Config, Controller, Role, RoleChange, Timeouts};
use dwc3::ep::{Completion, Endpoint, Request};
use dwc3::event::EventBuffer;
use dwc3::gadget::{Delegated, Gadget, Handled, Reply};
use dwc3::regs::EVENT_BUFFERS_SIZE;
use dwc3::wire::trb::RING_BYTES;
use dwc3_model::{Dwc3Model, HostResult, ModelConfig, pci_config};
use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{DmaBuffer, PciKey, Segment};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use usb::wire::ch9::{self, EndpointDescriptor, SetupPacket, Speed, descriptor, request};

pub type S = Sim<Dwc3Model>;
pub type Mm = SimMmio<Dwc3Model>;
pub type Dma = SimDma<Dwc3Model>;
pub type Ev = EventBuffer<Mm, Dma>;
pub type G = Gadget<Mm, Dma>;
pub type Ep = Endpoint<Dma, 16>;

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        soft_reset: Bound::new(us(100), us(1)),
        soft_reset_slow: Bound::new(ms(2), us(200)),
        phy_sync: us(50),
        mode_switch: ms(1),
        run_stop: Bound::new(ms(5), us(100)),
        ep_cmd: Bound::new(us(200), us(1)),
        generic_cmd: Bound::new(us(100), us(1)),
        end_transfer_settle: us(10),
        setup_phase: Bound::new(ms(2), us(100)),
        nostream_restart: ms(1),
        host_suspend: us(50),
        link_state: Bound::new(us(300), us(5)),
        host_exit: us(0),
    }
}

/// The configuration `Config::for_pci` picks for the model's id, with
/// [`fast`] bounds.
pub fn config_for(cfg: &ModelConfig) -> Config {
    let pci = pci_config(cfg);
    let mut c = Config::for_pci(PciKey::read_from(&pci)).expect("in dwc3_pci_id_table");
    c.timeouts = fast();
    c
}

/// The simulation, the attached controller and its event buffer.
pub struct World {
    pub sim: S,
    pub ctrl: Controller<Mm>,
    pub ev: Ev,
}

pub fn world(cfg: ModelConfig) -> World {
    let config = config_for(&cfg);
    world_with(cfg, &config)
}

pub fn world_with(cfg: ModelConfig, config: &Config) -> World {
    let sim = Sim::new(Dwc3Model::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), *config).expect("attach");
    let ev = EventBuffer::new(
        sim.mmio(),
        sim.alloc(EVENT_BUFFERS_SIZE, 64),
        ctrl.detected().imod_interval,
    )
    .expect("event buffer");
    World { sim, ctrl, ev }
}

/// Core init, the role `dr_mode` gives (device, for an Intel id), the
/// gadget, and the soft connect.
pub fn bring_up(w: &mut World) -> G {
    let World { sim, ctrl, ev } = w;
    sim.run(ctrl.init(&*sim, ev)).expect("core init");
    let rc = sim.run(ctrl.start(&*sim, ev)).expect("start");
    assert_eq!(rc, RoleChange::Device);
    assert_eq!(ctrl.role(), Some(Role::Device));
    let mut g = ctrl
        .gadget(sim.mmio(), sim.alloc(dwc3::gadget::EP0_MEM_BYTES, 64))
        .expect("gadget");
    sim.run(g.connect(&*sim, ev)).expect("connect");
    g
}

/// Handle what the event buffer holds now (one batch).
pub fn events(sim: &S, g: &mut G, ev: &mut Ev) -> Vec<Handled> {
    sim.run(async {
        let mut out = Vec::new();
        let batch = ev.batch(sim)?;
        for e in batch {
            let h = g.handle(sim, e).await?;
            if h != Handled::Nothing {
                out.push(h);
            }
        }
        Ok::<_, dwc3::Error>(out)
    })
    .expect("events")
}

/// Plug the host in and handle the reset and Connect Done.
pub fn plug(w: &mut World, g: &mut G, speed: Speed) -> Vec<Handled> {
    let now = w.sim.now();
    w.sim.with_device(|m, _| m.attach(speed, now));
    let mut seen = Vec::new();
    for _ in 0..20 {
        w.sim.advance(Duration::from_micros(200));
        seen.extend(events(&w.sim, g, &mut w.ev));
        if seen.iter().any(|h| matches!(h, Handled::Connected { .. })) {
            break;
        }
    }
    seen
}

pub const VID: u16 = 0x1d6b;
pub const PID: u16 = 0x0104;

/// The loopback function's descriptors.
pub fn device_descriptor(mps0: u8) -> [u8; 18] {
    [
        18, 1, 0x00, 0x02, 0xff, 0, 0, mps0, 0x6b, 0x1d, 0x04, 0x01, 0x00, 0x01, 0, 0, 0, 1,
    ]
}

pub fn config_descriptor(mps: u16) -> Vec<u8> {
    let m = mps.to_le_bytes();
    let mut v = vec![
        9, 2, 32, 0, 1, 1, 0, 0x80, 50, // configuration
        9, 4, 0, 0, 2, 0xff, 0, 0, 0, // interface
        7, 5, 0x81, 2, m[0], m[1], 0, // bulk IN 1
        7, 5, 0x01, 2, m[0], m[1], 0, // bulk OUT 1
    ];
    v[2] = v.len() as u8;
    v
}

/// The function: answers ep0 from a DMA reply buffer, owns the bulk
/// endpoints once configured, keeps completions.
pub struct Function {
    pub reply: Dma,
    pub out_buf: Dma,
    pub in_buf: Dma,
    pub out: Option<Ep>,
    pub inp: Option<Ep>,
    pub done: Vec<Completion>,
    pub ep0_done: Vec<dwc3::gadget::Ep0Done>,
    pub config: u8,
    pub mps: u16,
    pub burst: u8,
}

impl Function {
    pub fn new(sim: &S) -> Self {
        Self {
            reply: sim.alloc(512, 64),
            out_buf: sim.alloc(64 * 1024, 64),
            in_buf: sim.alloc(64 * 1024, 64),
            out: None,
            inp: None,
            done: Vec::new(),
            ep0_done: Vec::new(),
            config: 0,
            mps: 512,
            burst: 1,
        }
    }

    pub fn send(&mut self, bytes: &[u8], want: u16) -> Reply {
        let n = bytes.len().min(usize::from(want));
        self.reply.write_bytes(0, &bytes[..n]);
        self.reply.sync_for_device(0, n);
        Reply::In {
            data: Segment::new(self.reply.bus_addr(), n as u32),
            zero: n < usize::from(want),
        }
    }

    /// What a composite driver would answer.
    pub fn answer(&mut self, sim: &S, g: &mut G, s: dwc3::gadget::Setup) -> Reply {
        let p = s.packet;
        match s.kind {
            Delegated::SetConfiguration(cfg) => {
                if cfg == 0 {
                    self.unconfigure(sim, g);
                    self.config = 0;
                    return Reply::Status;
                }
                if cfg != 1 {
                    return Reply::Stall;
                }
                self.configure(sim, g);
                self.config = 1;
                Reply::Status
            }
            Delegated::Halt { ep, set } => {
                let e = if ep & 1 == 1 {
                    self.inp.as_mut()
                } else {
                    self.out.as_mut()
                };
                let Some(e) = e else { return Reply::Stall };
                if set {
                    sim.run(g.set_halt(sim, e, true)).expect("set halt");
                } else {
                    sim.run(g.clear_halt(sim, e, true)).expect("clear halt");
                }
                Reply::Status
            }
            Delegated::Request => match (p.request_type & ch9::TYPE_MASK, p.request) {
                (ch9::TYPE_STANDARD, request::GET_DESCRIPTOR) => match (p.value >> 8) as u8 {
                    descriptor::DEVICE => {
                        let d = device_descriptor(g.ep0_max_packet().min(255) as u8);
                        self.send(&d, p.length)
                    }
                    descriptor::CONFIG => {
                        let c = config_descriptor(self.mps);
                        self.send(&c, p.length)
                    }
                    _ => Reply::Stall,
                },
                (ch9::TYPE_STANDARD, request::GET_CONFIGURATION) => {
                    let c = [self.config];
                    self.send(&c, p.length)
                }
                // A vendor OUT request with data: receive it.
                (ch9::TYPE_VENDOR, 0x42) if !p.is_in() && p.length > 0 => Reply::Out {
                    buf: Segment::new(self.reply.bus_addr(), u32::from(p.length)),
                },
                (ch9::TYPE_VENDOR, 0x43) if p.length == 0 => Reply::Status,
                _ => Reply::Stall,
            },
        }
    }

    pub fn configure(&mut self, sim: &S, g: &mut G) {
        self.configure_pair(sim, g, 1);
    }
    pub fn configure_pair(&mut self, sim: &S, g: &mut G, number: u8) {
        let mk = |addr| EndpointDescriptor {
            address: addr,
            attributes: 2,
            max_packet_size: self.mps,
            interval: 0,
        };
        let mut i =
            Endpoint::new(sim.alloc(RING_BYTES, 64), mk(0x80 | number), self.burst).expect("ep in");
        let mut o =
            Endpoint::new(sim.alloc(RING_BYTES, 64), mk(number), self.burst).expect("ep out");
        sim.run(g.enable(sim, &mut i)).expect("enable in");
        sim.run(g.enable(sim, &mut o)).expect("enable out");
        self.inp = Some(i);
        self.out = Some(o);
    }

    pub fn unconfigure(&mut self, sim: &S, g: &mut G) {
        let done = Cell::new(0);
        for e in [self.inp.as_mut(), self.out.as_mut()].into_iter().flatten() {
            sim.run(g.disable(sim, e, &mut |_| done.set(done.get() + 1)))
                .expect("disable");
        }
        self.inp = None;
        self.out = None;
    }

    /// Route one handled event; returns true if it was consumed here.
    pub fn route(&mut self, sim: &S, g: &mut G, h: Handled) {
        match h {
            Handled::Setup(s) => {
                let r = self.answer(sim, g, s);
                sim.run(g.reply(sim, r)).expect("reply");
            }
            Handled::Endpoint(e) => {
                let done = &mut self.done;
                for ep in [self.inp.as_mut(), self.out.as_mut()].into_iter().flatten() {
                    let u = ep.on_event(&e, &mut |c| done.push(c));
                    if u.clear_stall_due {
                        sim.run(g.finish_clear_halt(sim, ep)).expect("finish clear");
                    }
                }
            }
            Handled::Ep0Done(d) => self.ep0_done.push(d),
            Handled::Reset | Handled::Disconnected => {
                let done = &mut self.done;
                for ep in [self.inp.as_mut(), self.out.as_mut()].into_iter().flatten() {
                    sim.run(g.flush(sim, ep, &mut |c| done.push(c)))
                        .expect("flush");
                }
            }
            _ => {}
        }
    }

    /// Queue a receive of `len` bytes on the OUT endpoint and kick it.
    pub fn receive(&mut self, sim: &S, g: &mut G, len: u32, cookie: u32) {
        let ep = self.out.as_mut().expect("configured");
        let seg = [Segment::new(self.out_buf.bus_addr(), len)];
        ep.queue(sim, &Request::new(&seg, cookie))
            .expect("queue out");
        g.kick(sim, ep).expect("kick out");
    }

    /// Queue `data` on the IN endpoint and kick it.
    pub fn transmit(&mut self, sim: &S, g: &mut G, data: &[u8], cookie: u32, zero: bool) {
        self.in_buf.write_bytes(0, data);
        self.in_buf.sync_for_device(0, data.len());
        let ep = self.inp.as_mut().expect("configured");
        let seg = [Segment::new(self.in_buf.bus_addr(), data.len() as u32)];
        let mut req = Request::new(&seg, cookie);
        req.zero = zero;
        ep.queue(sim, &req).expect("queue in");
        g.kick(sim, ep).expect("kick in");
    }
}

/// A single function or a composite owner for this simulated device.
pub trait Dispatch {
    fn dispatch(&mut self, sim: &S, g: &mut G, h: Handled);
}
impl Dispatch for Function {
    fn dispatch(&mut self, sim: &S, g: &mut G, h: Handled) {
        self.route(sim, g, h);
    }
}
/// Run the host's control transfer to completion, servicing events and
/// answering through `f`.
pub fn control(
    w: &mut World,
    g: &mut G,
    f: &mut impl Dispatch,
    setup: SetupPacket,
    out: &[u8],
) -> Option<Vec<u8>> {
    w.sim.with_device(|m, _| m.control(setup, out));
    for _ in 0..50 {
        w.sim.tick();
        for h in events(&w.sim, g, &mut w.ev) {
            f.dispatch(&w.sim, g, h);
        }
        if let Some(HostResult::Control(r)) = w.sim.with_device(|m, _| m.take_result()) {
            // Let the status stage's completion and the next SETUP TRB land.
            w.sim.tick();
            for h in events(&w.sim, g, &mut w.ev) {
                f.dispatch(&w.sim, g, h);
            }
            return r;
        }
        w.sim.advance(Duration::from_micros(50));
    }
    panic!("control transfer {setup:?} did not finish");
}

/// Service events until the host's pending transfers finish.
pub fn settle(w: &mut World, g: &mut G, f: &mut impl Dispatch) -> Vec<HostResult> {
    let mut out = Vec::new();
    for _ in 0..50 {
        w.sim.tick();
        for h in events(&w.sim, g, &mut w.ev) {
            f.dispatch(&w.sim, g, h);
        }
        while let Some(r) = w.sim.with_device(|m, _| m.take_result()) {
            out.push(r);
        }
        if w.sim.with_device(|m, _| m.pending_ops()) == 0 {
            w.sim.tick();
            for h in events(&w.sim, g, &mut w.ev) {
                f.dispatch(&w.sim, g, h);
            }
            return out;
        }
        w.sim.advance(Duration::from_micros(50));
    }
    out
}

/// Enumerate the function to the configured state: device descriptor,
/// address, configuration descriptor, SET_CONFIGURATION.
pub fn enumerate(w: &mut World, g: &mut G, f: &mut Function) {
    let d = control(
        w,
        g,
        f,
        SetupPacket::get_descriptor(descriptor::DEVICE, 0, 0, 64),
        &[],
    )
    .expect("device descriptor");
    assert_eq!(d.len(), 18);
    assert!(control(w, g, f, SetupPacket::set_address(7), &[]).is_some());
    let c = control(
        w,
        g,
        f,
        SetupPacket::get_descriptor(descriptor::CONFIG, 0, 0, 255),
        &[],
    )
    .expect("config descriptor");
    assert_eq!(c.len(), 32);
    assert!(control(w, g, f, SetupPacket::set_configuration(1), &[]).is_some());
}

pub fn pattern(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect()
}

/// Bring-up, the host plugged in at `speed`, and the loopback function
/// enumerated to the configured state.
pub fn configured_with(cfg: ModelConfig, config: &Config, speed: Speed) -> (World, G, Function) {
    let mut w = world_with(cfg, config);
    let mut g = bring_up(&mut w);
    let seen = plug(&mut w, &mut g, speed);
    let mut f = Function::new(&w.sim);
    f.mps = if speed >= Speed::Super { 1024 } else { 512 };
    for h in seen {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    (w, g, f)
}
