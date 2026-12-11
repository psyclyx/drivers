//! virtio-console scenarios against the model: probe (multiport and
//! single-port), the control-queue conversation of `virtcons_probe()` /
//! `handle_control_message()` (DEVICE_READY → PORT_ADD → PORT_READY →
//! CONSOLE_PORT / PORT_NAME / PORT_OPEN, the guest's PORT_OPEN, RESIZE),
//! port receive and transmit, the emergency write register, and faults.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use virtio::console::wire::{BAD_ID, Control, ControlEvent, DEVICE_READY, PORT_OPEN, PORT_READY};
use virtio::console::{
    self, ConsoleDevice, ConsoleFeatures, RX_BUF_LEN, control, port, rx_queue_index, tx_queue_index,
};
use virtio::error::{Invalid, Unsupported, Wait};
use virtio::features::Features;
use virtio::ring::Virtqueue;
use virtio::{Config, Error};
use virtio_model::{Backend, Fault, ModelConfig};

/// Control receive buffers kept posted.
const CTRL_BUFS: usize = 8;
/// Bytes per control receive buffer (header plus a port name).
const CTRL_BUF_LEN: usize = 128;
/// Port receive buffers kept posted per port.
const PORT_BUFS: usize = 4;

/// An owned decoded control event (the driver's `ControlEvent` borrows its
/// scratch buffer).
#[derive(Debug, Clone, PartialEq, Eq)]
enum Ev {
    Add(u32),
    Console(u32),
    Name(u32, Vec<u8>),
    Open(u32, bool),
    Resize(u32, u16, u16),
    Other(Control),
}

/// A live multiport console with ports 0 and 1 set up: per port a receive
/// queue with buffers posted and a transmit queue; the two control queues.
struct ConsoleWorld {
    sim: S,
    ctrl: Ctrl,
    dev: ConsoleDevice,
    crx: SplitQ,
    ctx: SplitQ,
    crx_bufs: Dma,
    cmd_buf: Dma,
    rx: [SplitQ; 2],
    tx: [SplitQ; 2],
    rx_bufs: [Dma; 2],
    next: u32,
}

impl ConsoleWorld {
    fn new(cfg: ModelConfig, config: Option<&Config>) -> Self {
        let (sim, mut ctrl) = match config {
            Some(c) => world_with(cfg, *c),
            None => world(cfg),
        };
        bring_up(&sim, &mut ctrl, Backend::Console);
        let dev = ConsoleDevice::identify(&ctrl).expect("probe");
        assert!(dev.multiport());
        let crx = split_queue(&sim, &ctrl, dev.ctrl_rx_queue().unwrap(), 16);
        let ctx = split_queue(&sim, &ctrl, dev.ctrl_tx_queue().unwrap(), 16);
        let rx = [0, 1].map(|p| split_queue(&sim, &ctrl, dev.rx_queue(p).unwrap(), 16));
        let tx = [0, 1].map(|p| split_queue(&sim, &ctrl, dev.tx_queue(p).unwrap(), 16));
        let mut live = Vec::new();
        for q in [&crx, &ctx].into_iter().chain(rx.iter()).chain(tx.iter()) {
            setup(&sim, &mut ctrl, q).expect("setup");
            live.push(q.index());
        }
        go_live(&sim, &mut ctrl, &live);
        let crx_bufs = sim.alloc(CTRL_BUFS * CTRL_BUF_LEN, 64);
        let rx_bufs = [0, 1].map(|_| sim.alloc(PORT_BUFS * RX_BUF_LEN, 64));
        let cmd_buf = sim.alloc(64, 64);
        let mut w = Self {
            sim,
            ctrl,
            dev,
            crx,
            ctx,
            crx_bufs,
            cmd_buf,
            rx,
            tx,
            rx_bufs,
            next: 1,
        };
        for i in 0..CTRL_BUFS as u32 {
            w.post_ctrl(i);
        }
        for p in 0..2 {
            for i in 0..PORT_BUFS as u32 {
                w.post_port(p, i);
            }
            w.rx[p].kick(&w.sim);
        }
        w.crx.kick(&w.sim);
        w
    }

    fn post_ctrl(&mut self, i: u32) {
        let seg = Segment::new(
            self.crx_bufs.bus_addr_at(i as usize * CTRL_BUF_LEN),
            CTRL_BUF_LEN as u32,
        );
        control::post_buf(&mut self.crx, &self.sim, seg, i).expect("post ctrl buf");
    }

    fn post_port(&mut self, p: usize, i: u32) {
        let seg = Segment::new(
            self.rx_bufs[p].bus_addr_at(i as usize * RX_BUF_LEN),
            RX_BUF_LEN as u32,
        );
        control::post_buf(&mut self.rx[p], &self.sim, seg, i).expect("post port buf");
    }

    /// Send one control message and wait for the device to take it.
    fn send(&mut self, msg: Control) -> Result<(), Error> {
        let t = *self.ctrl.timeouts();
        let token = self.next;
        self.next += 1;
        self.sim.run(control::send(
            &self.sim,
            &mut self.ctx,
            &mut self.cmd_buf,
            0,
            &msg,
            token,
            &t,
        ))
    }

    /// Drain the control receive queue, re-posting each buffer.
    fn events(&mut self) -> Vec<Ev> {
        let mut out = Vec::new();
        while let Some(u) = self.crx.poll_used(&self.sim) {
            let mut scratch = [0u8; CTRL_BUF_LEN];
            let ev = control::received(
                &self.crx_bufs,
                u.token as usize * CTRL_BUF_LEN,
                u.len,
                &mut scratch,
            )
            .expect("a control message");
            out.push(match ev {
                ControlEvent::PortAdd { port } => Ev::Add(port),
                ControlEvent::ConsolePort { port, .. } => Ev::Console(port),
                ControlEvent::PortName { port, name } => Ev::Name(port, name.to_vec()),
                ControlEvent::PortOpen { port, open } => Ev::Open(port, open),
                ControlEvent::Resize { port, cols, rows } => Ev::Resize(port, cols, rows),
                ControlEvent::PortRemove { .. } | ControlEvent::Unknown(_) => {
                    Ev::Other(Control::decode(&scratch[..]))
                }
            });
            self.post_ctrl(u.token);
        }
        self.crx.kick(&self.sim);
        out
    }

    /// The bytes port `p` received, re-posting each buffer.
    fn received(&mut self, p: usize) -> Vec<u8> {
        let mut v = Vec::new();
        while let Some(u) = self.rx[p].poll_used(&self.sim) {
            let n = port::received_len(u.len, RX_BUF_LEN as u32) as usize;
            let mut b = vec![0u8; n];
            self.rx_bufs[p].sync_for_cpu(u.token as usize * RX_BUF_LEN, n);
            self.rx_bufs[p].read_bytes(u.token as usize * RX_BUF_LEN, &mut b);
            v.extend_from_slice(&b);
            self.post_port(p, u.token);
        }
        self.rx[p].kick(&self.sim);
        v
    }

    /// `virtcons_probe()` + `handle_control_message()`: the whole
    /// handshake, as Linux answers each event.
    fn handshake(&mut self) -> Vec<Ev> {
        self.send(control::device_ready(true))
            .expect("DEVICE_READY");
        let mut all = Vec::new();
        let mut adds = self.events();
        all.extend(adds.clone());
        while let Some(ev) = adds.pop() {
            if let Ev::Add(p) = ev {
                self.send(control::port_ready(p, true)).expect("PORT_READY");
                let more = self.events();
                for e in &more {
                    // init_port_console(): a console port is opened by the guest.
                    if *e == Ev::Console(p) {
                        self.send(control::port_open(p, true)).expect("PORT_OPEN");
                    }
                }
                all.extend(more);
            }
        }
        all
    }
}

#[test]
fn probe_reads_max_nr_ports_and_lays_out_queues() {
    let (sim, mut ctrl) = world(ModelConfig::console());
    let f = bring_up(&sim, &mut ctrl, Backend::Console);
    assert!(ConsoleFeatures::from(f).contains(ConsoleFeatures::SUPPORTED));
    let dev = ConsoleDevice::identify(&ctrl).unwrap();
    assert_eq!(dev.max_nr_ports(), 4);
    assert_eq!(dev.num_queues(), 10);
    assert_eq!(u32::from(ctrl.num_queues().unwrap()), dev.num_queues());
    assert_eq!(dev.size(), None, "multiport resizes by control message");
    assert_eq!(dev.rx_queue(3), Ok(8));
    assert_eq!(dev.tx_queue(4), Err(Invalid::Port(4)));
    assert_eq!(
        (dev.ctrl_rx_queue(), dev.ctrl_tx_queue()),
        (Some(2), Some(3))
    );
}

#[test]
fn single_port_device_reads_its_size() {
    let mut cfg = ModelConfig::console();
    cfg.device_features = cfg
        .device_features
        .without(ConsoleFeatures::MULTIPORT.into());
    cfg.console.cols = 132;
    cfg.console.rows = 43;
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Console);
    let dev = ConsoleDevice::identify(&ctrl).unwrap();
    assert!(!dev.multiport());
    assert_eq!(dev.max_nr_ports(), 1);
    assert_eq!(dev.num_queues(), 2);
    assert_eq!(dev.size(), Some((132, 43)));
    assert_eq!(dev.ctrl_rx_queue(), None);
    assert_eq!(dev.tx_queue(1), Err(Invalid::Port(1)));
    // Without multiport, port 0's queues still carry data.
    let mut rx = split_queue(&sim, &ctrl, dev.rx_queue(0).unwrap(), 16);
    let mut tx = split_queue(&sim, &ctrl, dev.tx_queue(0).unwrap(), 16);
    setup(&sim, &mut ctrl, &rx).unwrap();
    setup(&sim, &mut ctrl, &tx).unwrap();
    go_live(&sim, &mut ctrl, &[0, 1]);
    let buf = sim.alloc(RX_BUF_LEN, 64);
    control::post_buf(
        &mut rx,
        &sim,
        Segment::new(buf.bus_addr(), RX_BUF_LEN as u32),
        0,
    )
    .unwrap();
    rx.kick(&sim);
    assert!(sim.with_device(|m, bus| m.console_inject(bus, 0, b"login: ")));
    let u = rx.poll_used(&sim).unwrap();
    let mut b = vec![0u8; port::received_len(u.len, RX_BUF_LEN as u32) as usize];
    buf.read_bytes(0, &mut b);
    assert_eq!(b, b"login: ");
    let mut out = sim.alloc(16, 16);
    out.write_bytes(0, b"root\n");
    let t = *ctrl.timeouts();
    let n = sim
        .run(port::write_sync(
            &sim,
            &mut tx,
            &[Segment::new(out.bus_addr(), 5)],
            1u32,
            &t,
        ))
        .unwrap();
    assert_eq!(n, 5);
    assert_eq!(
        sim.with_device(|m, _| m.console().output[&0].clone()),
        b"root\n"
    );
}

#[test]
fn bad_max_nr_ports_is_rejected() {
    let mut cfg = ModelConfig::console();
    cfg.console.max_nr_ports = 0;
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Console);
    assert_eq!(
        ConsoleDevice::identify(&ctrl),
        Err(Error::Invalid(Invalid::Port(0)))
    );
}

#[test]
fn control_handshake_follows_virtio_serial() {
    let mut w = ConsoleWorld::new(ModelConfig::console(), None);
    let evs = w.handshake();
    assert!(
        evs.contains(&Ev::Add(0)) && evs.contains(&Ev::Add(1)),
        "{evs:?}"
    );
    assert!(evs.contains(&Ev::Console(0)));
    assert!(!evs.contains(&Ev::Console(1)));
    assert!(evs.contains(&Ev::Name(1, b"org.example.p1".to_vec())));
    assert!(evs.contains(&Ev::Open(0, true)) && evs.contains(&Ev::Open(1, true)));
    let st = w.sim.with_device(|m, _| m.console().clone());
    assert!(st.ready);
    assert_eq!(st.ports_ready.iter().copied().collect::<Vec<_>>(), [0, 1]);
    assert_eq!(st.guest_open.iter().copied().collect::<Vec<_>>(), [0]);
    // The device saw DEVICE_READY first, for BAD_ID.
    assert_eq!(
        st.control_received[0],
        Control::new(BAD_ID, DEVICE_READY, 1)
    );
    assert!(
        st.control_received
            .iter()
            .all(|c| c.event == DEVICE_READY || c.event == PORT_READY || c.event == PORT_OPEN)
    );
    // The guest closes and reopens the serial port.
    w.send(control::port_open(1, true)).unwrap();
    w.send(control::port_open(0, false)).unwrap();
    let st = w.sim.with_device(|m, _| m.console().clone());
    assert_eq!(st.guest_open.iter().copied().collect::<Vec<_>>(), [1]);
}

#[test]
fn host_open_close_and_resize_arrive_as_events() {
    let mut w = ConsoleWorld::new(ModelConfig::console(), None);
    w.handshake();
    w.sim
        .with_device(|m, bus| m.console_host_open(bus, 1, false));
    w.sim
        .with_device(|m, bus| m.console_resize(bus, 0, 200, 60));
    assert_eq!(w.events(), [Ev::Open(1, false), Ev::Resize(0, 200, 60)]);
    // Messages sent while no buffer is posted wait for one.
    for _ in 0..(CTRL_BUFS + 3) {
        w.sim
            .with_device(|m, bus| m.console_host_open(bus, 1, true));
    }
    let first = w.events();
    let rest = w.events();
    assert_eq!(first.len() + rest.len(), CTRL_BUFS + 3);
    assert!(first.iter().chain(&rest).all(|e| *e == Ev::Open(1, true)));
}

#[test]
fn ports_receive_and_transmit() {
    let mut w = ConsoleWorld::new(ModelConfig::console(), None);
    w.handshake();
    assert!(
        w.sim
            .with_device(|m, bus| m.console_inject(bus, 0, b"hello "))
    );
    assert!(
        w.sim
            .with_device(|m, bus| m.console_inject(bus, 0, b"world"))
    );
    assert!(w.sim.with_device(|m, bus| m.console_inject(bus, 1, b"p1")));
    assert_eq!(w.received(0), b"hello world");
    assert_eq!(w.received(1), b"p1");
    // Non-blocking writes: add, kick, reclaim later.
    let mut out = w.sim.alloc(64, 16);
    out.write_bytes(0, b"abc");
    out.write_bytes(32, b"defg");
    port::write(&mut w.tx[1], &w.sim, &[Segment::new(out.bus_addr(), 3)], 10).unwrap();
    port::write(
        &mut w.tx[1],
        &w.sim,
        &[
            Segment::new(out.bus_addr_at(32), 2),
            Segment::new(out.bus_addr_at(34), 2),
        ],
        11,
    )
    .unwrap();
    w.tx[1].kick(&w.sim);
    let tokens: Vec<u32> =
        core::iter::from_fn(|| w.tx[1].poll_used(&w.sim).map(|u| u.token)).collect();
    assert_eq!(tokens, [10, 11]);
    // put_chars(): synchronous.
    let t = *w.ctrl.timeouts();
    let n = w
        .sim
        .run(port::write_sync(
            &w.sim,
            &mut w.tx[0],
            &[Segment::new(out.bus_addr(), 3)],
            12u32,
            &t,
        ))
        .unwrap();
    assert_eq!(n, 3);
    let st = w.sim.with_device(|m, _| m.console().clone());
    assert_eq!(st.output[&1], b"abcdefg");
    assert_eq!(st.output[&0], b"abc");
    assert_eq!(rx_queue_index(1), w.rx[1].index());
    assert_eq!(w.dev.rx_queue(1), Ok(w.rx[1].index()));
    assert_eq!(tx_queue_index(1), w.tx[1].index());
}

#[test]
fn emergency_write_needs_no_queue() {
    let (sim, mut ctrl) = world(ModelConfig::console());
    bring_up(&sim, &mut ctrl, Backend::Console);
    let dev = ConsoleDevice::identify(&ctrl).unwrap();
    // Before DRIVER_OK, with no queue set up.
    for b in b"panic!" {
        dev.emergency_write(&ctrl, *b).unwrap();
    }
    assert_eq!(
        sim.with_device(|m, _| m.console().emergency.clone()),
        b"panic!"
    );
    // Without the feature it is refused, and nothing is written.
    let mut cfg = ModelConfig::console();
    cfg.device_features = cfg
        .device_features
        .without(ConsoleFeatures::EMERG_WRITE.into());
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Console);
    let dev = ConsoleDevice::identify(&ctrl).unwrap();
    assert!(matches!(
        dev.emergency_write(&ctrl, b'x'),
        Err(Error::Unsupported(Unsupported::Feature(_)))
    ));
    assert!(sim.with_device(|m, _| m.console().emergency.is_empty()));
}

#[test]
fn dropped_kicks_time_out_in_bound() {
    let cfg = ModelConfig::console();
    let c = fast_config(&cfg);
    let mut w = ConsoleWorld::new(cfg, Some(&c));
    w.sim.with_device(|m, _| m.inject(Fault::DropKick));
    let t0 = w.sim.now();
    let r = w.send(control::device_ready(true));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::CtrlCommand,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = w.sim.now() - t0;
    assert!(
        waited >= fast().ctrl_cmd.limit && waited < fast().ctrl_cmd.limit + ms(5),
        "{waited:?}"
    );
    w.sim.with_device(|m, _| m.inject(Fault::DropKick));
    let out = w.sim.alloc(8, 8);
    let t = *w.ctrl.timeouts();
    let r = w.sim.run(port::write_sync(
        &w.sim,
        &mut w.tx[0],
        &[Segment::new(out.bus_addr(), 1)],
        99u32,
        &t,
    ));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Request,
                ..
            })
        ),
        "{r:?}"
    );
}

#[test]
fn broken_control_queue_and_vanished_device() {
    let mut w = ConsoleWorld::new(ModelConfig::console(), None);
    w.sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    assert!(matches!(
        w.send(control::device_ready(true)),
        Err(Error::Device(virtio::error::Fault::QueueBroken(_)))
    ));
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(w.sim.run(w.ctrl.reset(&w.sim)), Err(Error::Gone));
    assert!(w.rx[0].poll_used(&w.sim).is_none());
}

#[test]
fn lying_receive_length_is_clamped() {
    let mut w = ConsoleWorld::new(ModelConfig::console(), None);
    w.handshake();
    w.sim.with_device(|m, _| m.inject(Fault::UsedLenLie));
    assert!(w.sim.with_device(|m, bus| m.console_inject(bus, 0, b"x")));
    let u = w.rx[0].poll_used(&w.sim).unwrap();
    assert_eq!(u.len, u32::MAX);
    assert_eq!(
        port::received_len(u.len, RX_BUF_LEN as u32),
        RX_BUF_LEN as u32
    );
    // The control decoder clamps a lying length to its scratch and to the
    // buffer: no panic, and a too-short scratch yields no message.
    w.sim.with_device(|m, bus| m.console_resize(bus, 0, 1, 2));
    let u = w.crx.poll_used(&w.sim).unwrap();
    let off = u.token as usize * CTRL_BUF_LEN;
    let mut scratch = [0u8; CTRL_BUF_LEN];
    assert_eq!(
        control::received(&w.crx_bufs, off, u32::MAX, &mut scratch).map(|e| e.port()),
        Some(0)
    );
    let mut tiny = [0u8; 4];
    assert!(control::received(&w.crx_bufs, off, u32::MAX, &mut tiny).is_none());
}

#[test]
fn console_feature_set_matches_linux() {
    assert!(ConsoleFeatures::SUPPORTED.contains(ConsoleFeatures::LINUX));
    assert_eq!(
        console::wanted(virtio::Kind::Modern),
        Features(ConsoleFeatures::SUPPORTED.0)
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    /// Whatever the host sends a port, in whatever pieces, the port
    /// receives the same bytes in order (each piece fits one buffer).
    #[test]
    fn port_input_arrives_in_order(pieces in prop::collection::vec(prop::collection::vec(any::<u8>(), 1..300), 1..20), p in 0usize..2) {
        let mut w = ConsoleWorld::new(ModelConfig::console(), None);
        w.handshake();
        let mut want = Vec::new();
        let mut got = Vec::new();
        for piece in &pieces {
            w.sim.with_device(|m, bus| m.console_inject(bus, p as u32, piece));
            want.extend_from_slice(piece);
            got.extend(w.received(p));
        }
        prop_assert_eq!(got, want);
    }
}

/// `probe`'s auditors over the multiport bring-up, the whole control
/// handshake, port receive with reposting, and port transmit (sync and
/// not): every publish fenced, every buffer synced.
#[test]
fn console_bring_up_and_ports_pass_the_fence_and_sync_audits() {
    let mut w = ConsoleWorld::new(ModelConfig::console(), None);
    w.handshake();
    w.sim
        .with_device(|m, bus| m.console_resize(bus, 0, 200, 60));
    w.events();
    for _ in 0..6 {
        assert!(
            w.sim
                .with_device(|m, bus| m.console_inject(bus, 0, b"hello "))
        );
        assert_eq!(w.received(0), b"hello ");
    }
    let mut out = w.sim.alloc(64, 16);
    out.write_bytes(0, b"abc");
    out.sync_for_device(0, 3);
    port::write(&mut w.tx[1], &w.sim, &[Segment::new(out.bus_addr(), 3)], 10).unwrap();
    w.tx[1].kick(&w.sim);
    while w.tx[1].poll_used(&w.sim).is_some() {}
    let t = *w.ctrl.timeouts();
    w.sim
        .run(port::write_sync(
            &w.sim,
            &mut w.tx[0],
            &[Segment::new(out.bus_addr(), 3)],
            12u32,
            &t,
        ))
        .unwrap();
    assert_audits_clean(&w.sim, modern_map(&w.sim));
}
