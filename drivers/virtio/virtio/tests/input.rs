//! virtio-input scenarios against the model: `virtinput_probe()` over a
//! keyboard and a tablet (name, serial, ids, property and event bitmaps,
//! absolute-axis info), event delivery and re-posting on the event queue,
//! LED status on the status queue, and faults.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use virtio::error::{Invalid, Unsupported};
use virtio::input::wire::{AbsInfo, EVENT_LEN, Event, ev};
use virtio::input::{
    self, EVENT_BUFS, EVENT_QUEUE, InputDevice, STATUS_QUEUE, event_at, post_event_buf, send_status,
};
use virtio::ring::{AddError, Virtqueue};
use virtio::{Error, Features};
use virtio_model::{Backend, Fault, ModelConfig};

/// A live input device with `nbufs` event buffers posted.
struct InputWorld {
    sim: S,
    ctrl: Ctrl,
    dev: InputDevice,
    evq: SplitQ,
    stq: SplitQ,
    evbufs: Dma,
    stbuf: Dma,
}

impl InputWorld {
    fn new(cfg: ModelConfig, nbufs: usize) -> Self {
        let (sim, mut ctrl) = world(cfg);
        bring_up(&sim, &mut ctrl, Backend::Input);
        let dev = InputDevice::identify(&ctrl).expect("probe");
        let evq = split_queue(&sim, &ctrl, EVENT_QUEUE, 64);
        let stq = split_queue(&sim, &ctrl, STATUS_QUEUE, 16);
        setup(&sim, &mut ctrl, &evq).unwrap();
        setup(&sim, &mut ctrl, &stq).unwrap();
        go_live(&sim, &mut ctrl, &[EVENT_QUEUE, STATUS_QUEUE]);
        let evbufs = sim.alloc(nbufs * EVENT_LEN, 64);
        let stbuf = sim.alloc(16 * EVENT_LEN, 64);
        let mut w = Self {
            sim,
            ctrl,
            dev,
            evq,
            stq,
            evbufs,
            stbuf,
        };
        for i in 0..nbufs as u32 {
            w.post(i);
        }
        w.evq.kick(&w.sim);
        w
    }

    fn post(&mut self, i: u32) {
        let seg = Segment::new(
            self.evbufs.bus_addr_at(i as usize * EVENT_LEN),
            EVENT_LEN as u32,
        );
        post_event_buf(&mut self.evq, &self.sim, seg, i).expect("post event buf");
    }

    fn inject(&self, e: Event) -> bool {
        self.sim.with_device(|m, bus| m.inject_input_event(bus, e))
    }

    /// `virtinput_recv_events()`: take every used buffer, decode, re-post.
    fn drain(&mut self) -> Vec<Event> {
        let mut v = Vec::new();
        while let Some(u) = self.evq.poll_used(&self.sim) {
            v.push(event_at(&self.evbufs, u.token as usize * EVENT_LEN));
            self.post(u.token);
        }
        self.evq.kick(&self.sim);
        v
    }
}

#[test]
fn keyboard_probe_reads_every_query() {
    let w = InputWorld::new(ModelConfig::keyboard(), 8);
    let d = &w.dev;
    assert_eq!(d.name().as_str(), Some("QEMU Virtio Keyboard"));
    assert_eq!(d.serial().as_str(), Some("virtio-keyboard-0"));
    let ids = d.ids();
    assert_eq!(
        (ids.bustype, ids.vendor, ids.product, ids.version),
        (ev::BUS_VIRTUAL, 0x0627, 0x0001, 0x0001)
    );
    assert!(d.has_type(ev::KEY) && d.has_type(ev::LED) && d.has_type(ev::REP));
    assert!(!d.has_type(ev::REL) && !d.has_type(ev::ABS) && !d.has_type(ev::SW));
    for k in [
        ev::KEY_ESC,
        ev::KEY_A,
        ev::KEY_ENTER,
        ev::KEY_CAPSLOCK,
        0x7f,
        0xe3,
        0x160,
    ] {
        assert!(d.keys().is_set(usize::from(k)), "key {k:#x}");
    }
    assert!(!d.keys().is_set(0) && !d.keys().is_set(0x80) && !d.keys().is_set(0x161));
    assert_eq!(d.keys().iter().count(), 0x7f + 2);
    assert_eq!(d.led().iter().collect::<Vec<_>>(), [0, 1, 2]);
    assert!(!d.props().present());
    assert_eq!(d.abs_info(&w.ctrl, ev::ABS_X), None);
    assert_eq!(d.mt_slots(&w.ctrl), None);
}

#[test]
fn tablet_probe_reads_axes() {
    let w = InputWorld::new(ModelConfig::tablet(), 8);
    let d = &w.dev;
    assert_eq!(d.name().as_str(), Some("QEMU Virtio Tablet"));
    // No ID_DEVIDS: Linux falls back to BUS_VIRTUAL and zeros.
    let ids = d.ids();
    assert_eq!(
        (ids.bustype, ids.vendor, ids.product),
        (ev::BUS_VIRTUAL, 0, 0)
    );
    assert!(d.props().is_set(1), "INPUT_PROP_DIRECT");
    assert!(d.has_type(ev::KEY) && d.has_type(ev::REL) && d.has_type(ev::ABS));
    assert!(!d.has_type(ev::LED) && !d.has_type(ev::REP));
    assert!(d.keys().is_set(usize::from(ev::BTN_LEFT)));
    assert_eq!(d.rel().iter().collect::<Vec<_>>(), [8]);
    assert_eq!(d.abs().iter().collect::<Vec<_>>(), [0, 1]);
    let axis = AbsInfo {
        min: 0,
        max: 0x7fff,
        fuzz: 0,
        flat: 0,
        res: 0,
    };
    assert_eq!(d.abs_info(&w.ctrl, ev::ABS_X), Some(axis));
    assert_eq!(d.abs_info(&w.ctrl, ev::ABS_Y), Some(axis));
    assert_eq!(d.abs_info(&w.ctrl, 2), None, "axis not reported");
}

#[test]
fn custom_axes_and_multitouch_slots() {
    let mut cfg = ModelConfig::tablet();
    cfg.input.abs.push((
        ev::ABS_MT_SLOT,
        AbsInfo {
            min: 0,
            max: 9,
            fuzz: 0,
            flat: 0,
            res: 0,
        },
    ));
    cfg.input.abs[0].1 = AbsInfo {
        min: 0xffff_fc00,
        max: 1024,
        fuzz: 4,
        flat: 8,
        res: 12,
    };
    let w = InputWorld::new(cfg, 8);
    assert_eq!(w.dev.mt_slots(&w.ctrl), Some(10));
    let x = w.dev.abs_info(&w.ctrl, ev::ABS_X).unwrap();
    assert_eq!(
        (x.min.cast_signed(), x.max, x.fuzz, x.flat, x.res),
        (-1024, 1024, 4, 8, 12)
    );
}

#[test]
fn events_arrive_in_order_and_buffers_are_reposted() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), EVENT_BUFS);
    let mut sent = Vec::new();
    let mut got = Vec::new();
    for i in 0..200u16 {
        let e = if i % 3 == 2 {
            Event::syn_report()
        } else {
            Event::new(ev::KEY, ev::KEY_A + (i % 10), u32::from(i % 2))
        };
        sent.push(e);
        assert!(w.inject(e), "a buffer was posted");
        if i % 50 == 49 {
            // Drain in batches: 50 events never exceed the 64 buffers.
            let batch = w.drain();
            assert_eq!(batch.len(), 50);
            got.extend(batch);
        }
    }
    assert_eq!(w.sim.with_device(|m, _| m.input().delivered), 200);
    assert_eq!(w.drain(), []);
    assert_eq!(got, sent);
}

#[test]
fn events_wait_for_buffers() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 4);
    let evs: Vec<Event> = (0..10u16).map(|i| Event::new(ev::KEY, i + 1, 1)).collect();
    let now: Vec<bool> = evs.iter().map(|e| w.inject(*e)).collect();
    assert_eq!(
        now.iter().filter(|b| **b).count(),
        4,
        "only 4 buffers posted"
    );
    let mut got = w.drain();
    // Re-posting (and kicking) lets the queued events flow.
    while got.len() < 10 {
        let more = w.drain();
        assert!(
            !more.is_empty(),
            "queued events are delivered after re-posting"
        );
        got.extend(more);
    }
    assert_eq!(got, evs);
}

#[test]
fn led_status_reaches_the_device() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 8);
    let leds = [
        Event::new(ev::LED, ev::LED_CAPSL, 1),
        Event::new(ev::LED, ev::LED_NUML, 0),
        Event::syn_report(),
    ];
    for (i, e) in leds.iter().enumerate() {
        send_status(&mut w.stq, &w.sim, &mut w.stbuf, i * EVENT_LEN, e, i as u32).unwrap();
    }
    w.stq.kick(&w.sim);
    let done: Vec<u32> = core::iter::from_fn(|| w.stq.poll_used(&w.sim).map(|u| u.token)).collect();
    assert_eq!(done, [0, 1, 2]);
    assert_eq!(w.sim.with_device(|m, _| m.input().statuses.clone()), leds);
    // A status buffer that does not fit is refused before touching the ring.
    let free = w.stq.free();
    assert!(matches!(
        send_status(
            &mut w.stq,
            &w.sim,
            &mut w.stbuf,
            16 * EVENT_LEN - 4,
            &leds[0],
            9
        ),
        Err(AddError::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    assert_eq!(w.stq.free(), free);
}

#[test]
fn event_buffers_must_be_one_event() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 1);
    let seg = Segment::new(w.evbufs.bus_addr(), 16);
    assert!(matches!(
        post_event_buf(&mut w.evq, &w.sim, seg, 7),
        Err(AddError::Invalid(Invalid::Length(16)))
    ));
}

#[test]
fn dropped_status_kick_is_not_retried() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 8);
    w.sim.with_device(|m, _| m.inject(Fault::DropKick));
    let e = Event::new(ev::LED, ev::LED_CAPSL, 1);
    send_status(&mut w.stq, &w.sim, &mut w.stbuf, 0, &e, 1).unwrap();
    assert!(w.stq.kick(&w.sim), "the kick was due (and lost)");
    assert!(w.stq.poll_used(&w.sim).is_none());
    assert!(w.sim.with_device(|m, _| m.input().statuses.is_empty()));
    // As in Linux with EVENT_IDX: the device asked for one kick at index 0,
    // that kick is gone, and nothing later crosses the event, so further
    // kicks are suppressed. Recovery is a reset.
    send_status(
        &mut w.stq,
        &w.sim,
        &mut w.stbuf,
        EVENT_LEN,
        &Event::syn_report(),
        2,
    )
    .unwrap();
    assert!(!w.stq.kick(&w.sim));
    assert!(w.stq.poll_used(&w.sim).is_none());
    w.sim.run(w.ctrl.reset(&w.sim)).unwrap();
    assert!(w.sim.with_device(|m, _| m.input().statuses.is_empty()));
}

#[test]
fn lying_length_does_not_change_the_event() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 8);
    w.sim.with_device(|m, _| m.inject(Fault::UsedLenLie));
    let e = Event::new(ev::KEY, ev::KEY_ENTER, 1);
    assert!(w.inject(e));
    let u = w.evq.poll_used(&w.sim).unwrap();
    assert_eq!(u.len, u32::MAX);
    assert_eq!(event_at(&w.evbufs, u.token as usize * EVENT_LEN), e);
}

#[test]
fn bad_used_id_breaks_the_event_queue() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 8);
    w.sim.with_device(|m, _| m.inject(Fault::UsedBadId));
    w.inject(Event::new(ev::KEY, 1, 1));
    assert!(w.evq.poll_used(&w.sim).is_none());
    assert!(w.evq.fault().is_some());
}

#[test]
fn legacy_device_is_refused() {
    // virtio-input has no transitional PCI id; a legacy one is virtio-mmio
    // version 1, which offers no VERSION_1.
    let sim = sim::Sim::new(
        virtio_model::VirtioModel::new(ModelConfig::keyboard().mmio(1)),
        sim::DMA_BASE,
    );
    let xport = virtio::MmioTransport::attach(sim.mmio()).unwrap();
    let cfg = virtio::Config::for_mmio(xport.info()).unwrap();
    let mut ctrl = virtio::Controller::new(xport, cfg).unwrap();
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(&sim, input::wanted(ctrl.kind())).unwrap();
    ctrl.features_ok(&sim).unwrap();
    assert!(!ctrl.features().contains(Features::VERSION_1));
    assert_eq!(
        InputDevice::identify(&ctrl),
        Err(Error::Unsupported(Unsupported::NoVersion1))
    );
}

#[test]
fn vanished_device_is_gone() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), 8);
    w.sim.with_device(|m, _| m.vanish());
    assert!(!w.inject(Event::new(ev::KEY, 1, 1)));
    assert_eq!(w.drain(), []);
    assert_eq!(w.sim.run(w.ctrl.reset(&w.sim)), Err(Error::Gone));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    /// Any event stream, drained at arbitrary points, comes out exactly as
    /// it went in, through a ring smaller than the stream.
    #[test]
    fn event_stream_roundtrips(
        evs in prop::collection::vec((0u16..=ev::MAX, any::<u16>(), any::<u32>(), any::<bool>()), 1..120)
    ) {
        let mut w = InputWorld::new(ModelConfig::tablet(), 16);
        let mut got = Vec::new();
        let mut want = Vec::new();
        for (t, c, v, drain) in evs {
            let e = Event::new(t, c, v);
            want.push(e);
            w.inject(e);
            if drain {
                got.extend(w.drain());
            }
        }
        for _ in 0..want.len() {
            got.extend(w.drain());
        }
        prop_assert_eq!(got, want);
    }
}

/// `probe`'s auditors over the keyboard's bring-up, 200 events through
/// the event queue with reposting, and LED status: `event_at` syncs what
/// it decodes, `send_status` what it stages.
#[test]
fn input_bring_up_events_and_status_pass_the_fence_and_sync_audits() {
    let mut w = InputWorld::new(ModelConfig::keyboard(), EVENT_BUFS);
    for i in 0..200u16 {
        assert!(w.inject(Event::new(ev::KEY, ev::KEY_A + (i % 10), u32::from(i % 2))));
        if i % 50 == 49 {
            assert_eq!(w.drain().len(), 50);
        }
    }
    let leds = [Event::new(ev::LED, ev::LED_CAPSL, 1), Event::syn_report()];
    for (i, e) in leds.iter().enumerate() {
        send_status(&mut w.stq, &w.sim, &mut w.stbuf, i * EVENT_LEN, e, i as u32).unwrap();
    }
    w.stq.kick(&w.sim);
    while w.stq.poll_used(&w.sim).is_some() {}
    assert_audits_clean(&w.sim, modern_map(&w.sim));
}
