//! Satellite startup and correlated SLIMbus transfers over MMIO.
mod common;
use common::*;
use hw::{Kind, time::ms};
use sim::{DMA_BASE, Device, Sim};
use slim_ngd::{
    Controller, Dialect, Error, Fault, Frame, Invalid, Pio, Resume, State, Suspend, Wait, regs,
    wire,
};
use slim_ngd_model::{Fault as Inject, ModelConfig, Service};
use slimbus::{
    Access, Bus, Client, Command, Disconnect, Elemental, Flow, Format, Manager, Route, Schedule,
    Space, Stream,
};

#[test]
fn both_register_layouts_and_preassigned_controller() {
    for revision in [0, 0x105] {
        for id in [4, 5] {
            for assigned in [false, true] {
                let profile = ModelConfig {
                    revision,
                    id,
                    assigned,
                    pipes: None,
                    ..ModelConfig::default()
                };
                let s = Sim::new(model(profile), DMA_BASE);
                let mut service = Service::default();
                let mut c = Controller::new(s.mmio(), Pio, config(profile)).unwrap();
                assert_eq!(s.run(c.resolve(&s, EA)), Err(Invalid::State.into()));
                s.run(c.start(&mut service, &s)).unwrap();
                assert_eq!(service.selected, Some(2));
                assert!(service.active);
                assert_eq!(c.identity().unwrap().base, regs::base(revision, id));
                assert!(c.identity().unwrap().assigned());
                s.with_device(|m, _| {
                    assert_eq!(m.sent.len(), usize::from(!assigned));
                    assert!(m.running());
                });
                assert_eq!(s.run(c.resolve(&s, EA)), Ok(Some(la())));
                assert_eq!(s.run(c.resolve(&s, Elemental([4; 6]))), Ok(None));
                s.run(c.stop(&mut service, &s)).unwrap();
                assert_eq!(c.state(), State::Stopped);
                assert!(!service.active);
            }
        }
    }
}
#[test]
fn register_exchange_preserves_all_ones() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    let client = Client(la());
    let mut buf = [0; 32];
    s.run(client.write_bytes(&mut c, &s, Space::Value, 0x840, &[0xff; 32]))
        .unwrap();
    s.run(client.read_bytes(&mut c, &s, Space::Value, 0x840, &mut buf))
        .unwrap();
    assert_eq!(buf, [0xff; 32]);
    let mut old = [0; 4];
    let access = Access::exchange(Space::Value, 0x844, &[3; 4], &mut old).unwrap();
    s.run(c.transfer(&s, la(), access)).unwrap();
    assert_eq!(old, [0xff; 4]);
    assert_eq!(s.run(client.read(&mut c, &s, 0x847)), Ok(3));
    let clear = Access::exchange(Space::Information, 0x31, &[0xc1], &mut old[..1]).unwrap();
    s.run(c.transfer(&s, la(), clear)).unwrap();
    assert_eq!(old[0], 0xf5);
    s.run(client.read_bytes(&mut c, &s, Space::Information, 0x31, &mut old[..1]))
        .unwrap();
    assert_eq!(old[0], 0x34);
    s.run(c.repeat(&s, la(), 0x88, &[4, 5, 6, 7])).unwrap();
    assert_eq!(s.run(client.read(&mut c, &s, 0x88)), Ok(7));
    s.with_device(|m, _| assert_eq!(m.repeated, [(la(), 0x88, vec![4, 5, 6, 7])]));
    s.run(c.stop(&mut service, &s)).unwrap();
}
#[test]
fn unsolicited_and_late_frames_are_distinct() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    let irq = c.irq_handle().unwrap();
    let event = Frame::new(0, 0x29, None, &[3, 4, 5]).unwrap();
    s.with_device(|m, _| {
        m.post(event);
        assert!(m.irq_asserted());
    });
    let captured = irq.take_irq().unwrap();
    assert!(captured.frame.is_some());
    s.with_device(|m, _| assert!(!m.irq_asserted()));
    c.on_irq(&s, captured).unwrap();
    assert_eq!(c.notice(), Some(event));
    s.with_device(|m, _| m.inject(Inject::Stale));
    assert_eq!(s.run(c.resolve(&s, EA)), Ok(Some(la())));
    assert_eq!(c.notice().unwrap().code(), wire::ADDRESS);
    for _ in 0..10 {
        s.with_device(|m, _| m.post(event));
        c.poll(&s).unwrap();
    }
    assert_eq!(c.lost(), 2);
    for _ in 0..8 {
        assert_eq!(c.notice(), Some(event));
    }
    assert_eq!(c.notice(), None);
    s.with_device(|m, _| m.inject(Inject::Interrupt(1 << 29)));
    assert_eq!(c.poll(&s), Err(Fault::Interrupt(1 << 29).into()));
    s.run(c.stop(&mut service, &s)).unwrap();
}
#[test]
fn capture_rejects_malformed_packet_then_advances() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    s.with_device(|m, _| m.raw(&[1, 0, 0, 0]));
    assert_eq!(c.take_irq(), Err(Fault::Frame.into()));
    assert_eq!(c.take_irq().unwrap().status.0, 0);
    s.with_device(|m, _| m.post(Frame::new(6, 0, Some(2), &[0; 4]).unwrap()));
    c.poll(&s).unwrap();
    assert!(c.needs_report());
    assert_eq!(s.run(c.resolve(&s, EA)), Err(Fault::Restart.into()));
    s.run(c.renegotiate(&s)).unwrap();
    assert!(!c.needs_report());
    assert_eq!(s.run(c.resolve(&s, EA)), Ok(Some(la())));
    s.run(c.stop(&mut service, &s)).unwrap();
}
#[test]
fn checks_nacks_lengths_and_address_echo() {
    let s = world();
    let mut service = Service::default();
    s.with_device(|m, _| m.inject(Inject::Nack));
    let mut c = up(&s, &mut service);
    s.with_device(|m, _| {
        assert_eq!(m.sent.len(), 2);
        m.inject(Inject::Nack);
    });
    let err = s.run(c.resolve(&s, EA)).unwrap_err();
    assert!(matches!(err, Error::Device(Fault::Interrupt(_))));
    s.with_device(|m, _| m.inject(Inject::WrongAddress));
    assert_eq!(s.run(c.resolve(&s, EA)), Err(Fault::Reply.into()));
    let mut out = [0xcc; 8];
    let access = Access::read(Space::Value, 0x11, &mut out).unwrap();
    s.with_device(|m, _| m.inject(Inject::Long));
    assert_eq!(
        s.run(c.transfer(&s, la(), access)),
        Err(Fault::Reply.into())
    );
    assert_eq!(out, [0xcc; 8]);
    s.with_device(|m, _| m.inject(Inject::Manager(7)));
    assert_eq!(
        s.run(c.command(
            &s,
            Command::Reserve {
                owner: la(),
                slots: 20
            }
        )),
        Err(Fault::Nack(7).into())
    );
    s.run(c.command(&s, Command::Reconfigure { owner: la() }))
        .unwrap();
    s.with_device(|m, _| assert_eq!(m.bus.slots(la()), 0));
    s.run(c.stop(&mut service, &s)).unwrap();
}
#[test]
fn cancel_then_drain_without_replay() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    s.with_device(|m, _| m.inject(Inject::Reply));
    let mut out = [0; 3];
    let a = Access::read(Space::Value, 5, &mut out).unwrap();
    assert_eq!(
        s.run_within(hw::time::us(50), c.transfer(&s, la(), a)),
        None
    );
    assert!(c.pending());
    assert_eq!(s.run(c.resolve(&s, EA)), Err(Invalid::Pending.into()));
    assert_eq!(
        s.run(c.suspend(&mut service, &s, Suspend::Runtime)),
        Err(Invalid::Pending.into())
    );
    s.with_device(|m, _| {
        let tid = m.sent.last().unwrap().payload()[0];
        m.post(Frame::new(0, 0x64, Some(5), &[tid, 4, 5, 6]).unwrap());
    });
    let frame = s.run(c.drain(&s)).unwrap().unwrap();
    assert_eq!(&frame.payload()[1..], &[4, 5, 6]);
    assert_eq!(out, [0; 3]);
    s.with_device(|m, _| assert_eq!(m.sent.len(), 2));
    s.run(c.stop(&mut service, &s)).unwrap();
}
#[test]
fn lost_reply_can_be_retired_but_busy_tx_requires_shutdown() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    s.with_device(|m, _| m.inject(Inject::Reply));
    let reply = s.run_within(ms(3), c.resolve(&s, EA)).unwrap();
    assert!(matches!(
        reply,
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    c.discard_reply().unwrap();
    s.with_device(|m, _| m.inject(Inject::Sent));
    let tx = s.run_within(ms(3), c.resolve(&s, EA)).unwrap();
    assert!(matches!(
        tx,
        Err(Error::Timeout {
            waiting_for: Wait::Transmit,
            ..
        })
    ));
    assert_eq!(c.discard_reply(), Err(Invalid::Pending.into()));
    s.run(c.stop(&mut service, &s)).unwrap();
    s.run(c.start(&mut service, &s)).unwrap();
    assert_eq!(s.run(c.resolve(&s, EA)), Ok(Some(la())));
    s.run(c.stop(&mut service, &s)).unwrap();
}
#[test]
fn startup_faults_are_bounded_and_stop_releases_vote() {
    for fault in [Inject::Capability, Inject::Address, Inject::Enable] {
        let s = world();
        let mut service = Service::default();
        s.with_device(|m, _| m.inject(fault));
        let mut c = Controller::new(s.mmio(), Pio, fast()).unwrap();
        let r = s
            .run_within(ms(5), c.start(&mut service, &s))
            .unwrap()
            .unwrap_err();
        assert_eq!(
            r.kind(),
            if matches!(fault, Inject::Enable) {
                Kind::Device
            } else {
                Kind::Timeout
            }
        );
        assert_eq!(c.state(), State::Failed);
        s.run(c.stop(&mut service, &s)).unwrap();
        assert!(!service.active);
    }
}
#[test]
fn maximum_group_stages_in_multiple_messages() {
    for dialect in [Dialect::Sps, Dialect::Linux] {
        let profile = ModelConfig {
            dialect,
            ..ModelConfig::default()
        };
        let s = Sim::new(model(profile), DMA_BASE);
        let mut service = Service::default();
        let mut c = Controller::new(s.mmio(), Pio, config(profile)).unwrap();
        s.run(c.start(&mut service, &s)).unwrap();
        let routes = core::array::from_fn::<_, 32, _>(|i| Route {
            port: i as u8,
            channel: 128 + i as u8,
        });
        let sched = Schedule::new(c.framer(), Flow::Source, Format::pcm(8_000, 16)).unwrap();
        let mut group = Stream::<32>::new(la(), sched, &routes, Disconnect::Last).unwrap();
        s.run(group.start(&mut c, &s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.bus.used(), 32 * 8);
            assert_eq!(
                m.sent
                    .iter()
                    .filter(|f| f.code() == wire::DEFINE_ACTIVATE)
                    .count(),
                2
            );
        });
        s.run(group.pause(&mut c, &s)).unwrap();
        s.run(group.resume(&mut c, &s)).unwrap();
        s.run(group.stop(&mut c, &s)).unwrap();
        s.with_device(|m, _| assert_eq!(m.bus.used(), 0));
        s.run(c.stop(&mut service, &s)).unwrap();
    }
}
#[test]
fn suspend_detects_loss_of_registers_and_removal() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    s.run(c.check_framer(&mut service, &s)).unwrap();
    s.run(c.suspend(&mut service, &s, Suspend::Runtime))
        .unwrap();
    assert_eq!(c.state(), State::Asleep);
    assert!(c.take_irq().is_err());
    assert_eq!(s.run(c.resume(&mut service, &s)), Ok(Resume::Retained));
    s.run(c.suspend(&mut service, &s, Suspend::Deferred))
        .unwrap();
    s.with_device(|m, _| m.reset());
    assert_eq!(s.run(c.resume(&mut service, &s)), Ok(Resume::Reinitialized));
    assert_eq!(s.run(c.resolve(&s, EA)), Ok(Some(la())));
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.stop(&mut service, &s)), Err(Error::Gone));
    let (_, _, power) = c.after_reset(&s);
    assert!(!power.active());
}

#[test]
fn successful_waits_report_ready() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    s.with_device(|m, _| m.inject(Inject::Stale));
    s.run(c.resolve(&s, EA)).unwrap();
    s.run(c.suspend(&mut service, &s, Suspend::Deferred))
        .unwrap();
    s.run(c.resume(&mut service, &s)).unwrap();
    s.run(c.stop(&mut service, &s)).unwrap();
    let mut count = 0;
    for r in s.records() {
        if let probe::Record::Waited { outcome, .. } = r.record {
            assert!(matches!(outcome, hw::event::Outcome::Ready), "{r:?}");
            count += 1;
        }
    }
    assert!(count > 4);
}

#[test]
fn stale_and_already_polled_snapshots_cannot_reenter_the_notice_queue() {
    let s = world();
    let mut service = Service::default();
    let mut c = up(&s, &mut service);
    let irq = c.irq_handle().unwrap();
    let notice = Frame::new(0, 0x29, None, &[0x41, 0x42]).unwrap();
    s.with_device(|m, _| m.post(notice));
    let old = irq.take_irq().unwrap();
    assert_eq!(old.frame, Some(notice));
    s.run(c.suspend(&mut service, &s, Suspend::Runtime))
        .unwrap();
    assert_eq!(s.run(c.resume(&mut service, &s)), Ok(Resume::Retained));
    assert_eq!(c.on_irq(&s, old), Err(Invalid::Stale.into()));
    assert_eq!(c.notice(), None);
    s.with_device(|m, _| m.post(notice));
    let consumed = c.poll(&s).unwrap();
    assert_eq!(consumed.frame, Some(notice));
    assert_eq!(c.on_irq(&s, consumed), Err(Invalid::Stale.into()));
    assert_eq!(c.notice(), Some(notice));
    assert_eq!(c.notice(), None);
    s.with_device(|m, _| m.post(notice));
    let fresh = c.take_irq().unwrap();
    c.on_irq(&s, fresh).unwrap();
    assert_eq!(c.notice(), Some(notice));
    s.run(c.stop(&mut service, &s)).unwrap();
}
