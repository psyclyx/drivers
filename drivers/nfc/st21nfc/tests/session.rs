//! Managed NCI control, flow control, IRQ and cancellation.
use gpio::Line;
use hw::{Bound, time::ms};
use i2c_model::{SimI2c, TargetBus};
use nci::{
    Command, Tag,
    connection::Destination,
    op,
    rf::{self, Direction, Map, Mode, Scan},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use st21nfc::{
    ADDRESS, Config, Controller, Error, Fault, Invalid, Port, State, Wait,
    irq::{Event, IrqHandle},
};
use st21nfc_model::{
    Fault as Injection, ModelConfig, Script, St21,
    pins::{Pads, Pin},
};

fn config() -> Config {
    let mut cfg = Config::new(ADDRESS);
    cfg.timeouts.response = Bound::new(ms(30), ms(1));
    cfg
}
fn fixture(limit: u8) -> (Sim<FlatRegs>, Controller, SimI2c) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut target = St21::new(ModelConfig::default());
    target.max_control(limit);
    target.hci(3, 1, true);
    let mut bus = SimI2c::new(TargetBus::new().with(ADDRESS, target));
    let mut ctrl = Controller::new(config());
    let mut polls = 0;
    let mut buf = [0; 258];
    let mut port = Port::new(&mut bus, &h, &mut buf).gate(|| {
        polls += 1;
        Ok(polls > 2)
    });
    let info = h.run(ctrl.start_on(&mut port, |_| {})).unwrap();
    assert_eq!(info.max_control, limit);
    assert_eq!(polls, 5);
    (h, ctrl, bus)
}
fn peer(bus: &mut SimI2c) -> &mut St21 {
    bus.bus.target_mut::<St21>(ADDRESS).unwrap()
}
fn cmd(code: u16, payload: &[u8]) -> Command<'_> {
    Command::new(code, payload).unwrap()
}
#[test]
fn interleaved_control() {
    let (h, mut ctrl, mut bus) = fixture(3);
    let p = peer(&mut bus);
    p.script(
        Script::expect(op::GET_CONFIG, &[4, 1, 2, 3, 4])
            .packet(Tag::Notification(0xf10), true, &[7])
            .packet(Tag::Response(op::GET_CONFIG), true, &[0, 1])
            .packet(Tag::Data(1), true, &[11])
            .packet(Tag::Notification(0xf10), false, &[8, 9])
            .packet(Tag::Data(1), false, &[12])
            .packet(Tag::Response(op::GET_CONFIG), false, &[3, 1, 5]),
    );
    let mut notes = [0; 32];
    let mut session = ctrl.session(&mut notes).unwrap();
    let mut frames = vec![];
    let mut buf = [0; 258];
    let mut reply = [0; 32];
    let response = h
        .run(session.command(
            &mut Port::new(&mut bus, &h, &mut buf),
            cmd(op::GET_CONFIG, &[4, 1, 2, 3, 4]),
            &mut reply,
            |p| frames.push((p.tag, p.more, p.payload.to_vec())),
        ))
        .unwrap();
    assert_eq!(response.status, 0);
    let list = nci::params::List::counted(response.parameters).unwrap();
    assert_eq!(list.lookup(3), Some(&[5][..]));
    assert_eq!(
        frames,
        [
            (Tag::Data(1), true, vec![11]),
            (Tag::Notification(0xf10), false, vec![7, 8, 9]),
            (Tag::Data(1), false, vec![12])
        ]
    );
    assert_eq!(session.connection(1).unwrap().limit(), 3);
    let p = peer(&mut bus);
    assert_eq!(p.invalid, 0);
    assert_eq!(p.remaining(), 0);
    assert_eq!(p.messages[2], [0x30, 3, 3, 4, 1, 2]);
    assert_eq!(p.messages[3], [0x20, 3, 2, 3, 4]);
    drop(session);
    assert!(ctrl.session(&mut notes).is_err());
}
#[test]
fn configuration_discovery_and_link() {
    let (h, mut ctrl, mut bus) = fixture(32);
    let mut notes = [0; 256];
    let mut session = ctrl.session(&mut notes).unwrap();
    let mut scratch = [0; 258];
    let mut payload = [0; 64];
    let mut reply = [0; 32];
    let p = peer(&mut bus);
    p.script(Script::expect(op::DISCOVER_MAP, &[1, 4, 1, 2]).reply(&[0]));
    p.script(
        Script::expect(op::DISCOVER, &[1, 0, 1])
            .reply(&[0])
            .notify(op::DISCOVER, &[7, 4, 0, 5, 0, 0, 0, 1, 0x20, 0]),
    );
    p.script(Script::expect(op::SELECT, &[7, 4, 2]).reply(&[0]));
    h.run_within(ms(100), async {
        let mut port = Port::new(&mut bus, &h, &mut scratch);
        let mapping = rf::map(
            &mut payload,
            &[Map {
                protocol: 4,
                direction: Direction::Poll,
                interface: 2,
            }],
        )
        .unwrap();
        assert_eq!(
            session
                .command(&mut port, mapping, &mut reply, |_| {})
                .await
                .unwrap()
                .status,
            0
        );
        let scan = rf::discover(
            &mut payload,
            &[Scan {
                mode: Mode::POLL_A,
                frequency: 1,
            }],
        )
        .unwrap();
        assert_eq!(
            session
                .command(&mut port, scan, &mut reply, |_| {})
                .await
                .unwrap()
                .status,
            0
        );
        let mut select = None;
        assert!(
            session
                .pump(&mut port, |p| {
                    assert_eq!(p.tag, Tag::Notification(op::DISCOVER));
                    select = Some(rf::Discovery::parse(p.payload).unwrap().select(2));
                })
                .await
                .unwrap()
        );
        assert_eq!(
            session
                .command(
                    &mut port,
                    cmd(op::SELECT, &select.unwrap()),
                    &mut reply,
                    |_| {}
                )
                .await
                .unwrap()
                .status,
            0
        );
    })
    .unwrap();
    peer(&mut bus).activate(7, 2, 1, true);
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    assert!(h.run(session.pump(&mut io, |_| {})).unwrap());
    assert_eq!(session.active().unwrap().id, 7);
    let mut grants = 0;
    h.run(session.transmit(&mut io, 0, &[1, 2, 3, 4, 5], |p| {
        assert_eq!(p.tag, Tag::Notification(op::CREDITS));
        grants += 1;
    }))
    .unwrap();
    assert_eq!(grants, 2);
    assert_eq!(session.submitted(), 5);
    assert_eq!(session.connection(0).unwrap().available(), Some(0));
    assert!(h.run(session.pump(&mut io, |_| {})).unwrap());
    assert_eq!(session.connection(0).unwrap().available(), Some(1));
    let p = peer(&mut bus);
    assert_eq!(p.data, [(0, vec![1, 2, 3, 4, 5])]);
    assert_eq!(p.invalid, 0);
    p.queue(Tag::Notification(op::DEACTIVATE), &[3, 2]);
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    assert!(h.run(session.pump(&mut io, |_| {})).unwrap());
    assert_eq!(session.active(), None);
    assert_eq!(session.connection(0), None);
    assert_eq!(
        h.run(session.transmit(&mut io, 0, &[1], |_| {})),
        Err(Invalid::Connection(0).into())
    );
}
#[test]
fn dynamic_connection_and_close() {
    let (h, mut ctrl, mut bus) = fixture(4);
    let mut events = [0; 256];
    let mut session = ctrl.session(&mut events).unwrap();
    let dst = Destination::Environment {
        id: 6,
        interface: 1,
    }
    .create();
    let p = peer(&mut bus);
    p.script(Script::expect(op::CREATE, &dst).reply(&[0, 2, 255, 3]));
    p.connection(3, 2, 255, false);
    p.script(Script::expect(op::CLOSE, &[3]).reply(&[0]));
    let mut buf = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut buf);
    let mut reply = [0; 4];
    assert_eq!(
        h.run(session.command(&mut io, cmd(op::CREATE, &dst), &mut [0; 3], |_| {})),
        Err(Invalid::Reply(4).into())
    );
    let r = h
        .run(session.command(&mut io, cmd(op::CREATE, &dst), &mut reply, |_| {}))
        .unwrap();
    assert_eq!(r.parameters, [2, 255, 3]);
    h.run(session.transmit(&mut io, 3, &[4, 5, 6], |_| {}))
        .unwrap();
    assert_eq!(session.connection(3).unwrap().available(), None);
    for id in [0, 1, 4] {
        let err = h
            .run(session.command(&mut io, cmd(op::CLOSE, &[id]), &mut reply, |_| {}))
            .unwrap_err();
        assert_eq!(err, Invalid::Connection(id).into());
    }
    h.run(session.command(&mut io, cmd(op::CLOSE, &[3]), &mut reply, |_| {}))
        .unwrap();
    assert_eq!(session.connection(3), None);
    assert_eq!(peer(&mut bus).data, [(3, vec![4, 5, 6])]);
    assert_eq!(peer(&mut bus).invalid, 0);
}
#[test]
fn short_reply_and_device_status() {
    let (h, mut ctrl, mut bus) = fixture(5);
    let p = peer(&mut bus);
    p.script(
        Script::expect(op::GET_CONFIG, &[0])
            .packet(Tag::Response(op::GET_CONFIG), true, &[0, 1, 3])
            .reply(&[3, 2, 1, 7]),
    );
    p.script(Script::expect(op::GET_CONFIG, &[0]).reply(&[9, 1, 3]));
    let mut notes = [0; 16];
    let mut session = ctrl.session(&mut notes).unwrap();
    let mut scratch = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    let query = cmd(op::GET_CONFIG, &[0]);
    let mut reply = [0; 3];
    assert_eq!(
        h.run(session.command(&mut io, query, &mut reply, |_| {})),
        Err(Invalid::Reply(7).into())
    );
    assert!(!session.controller().must_reset());
    let r = h
        .run(session.command(&mut io, query, &mut reply, |_| {}))
        .unwrap();
    assert_eq!(r.status, 9);
    assert_eq!(r.parameters, [1, 3]);
    assert_eq!(
        h.run(session.command(&mut io, cmd(op::RESET, &[0]), &mut reply, |_| {})),
        Err(Invalid::State.into())
    );
}
#[test]
fn blocked_and_released() {
    let (h, mut ctrl, mut bus) = fixture(32);
    let mut notes = [0; 64];
    let mut session = ctrl.session(&mut notes).unwrap();
    peer(&mut bus).activate(4, 2, 0, false);
    let mut scratch = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    assert!(h.run(session.pump(&mut io, |_| {})).unwrap());
    assert!(matches!(
        h.run(session.transmit(&mut io, 0, &[7], |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Credit,
            ..
        })
    ));
    assert!(!session.controller().must_reset());
    let p = peer(&mut bus);
    p.grant(0, 1);
    p.queue(Tag::Notification(op::DEACTIVATE), &[0, 2]);
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    assert_eq!(
        h.run(session.transmit(&mut io, 0, &[1, 2, 3], |_| {})),
        Err(Fault::Closed(0).into())
    );
    assert_eq!(session.submitted(), 2);
    assert!(!session.controller().must_reset());
    peer(&mut bus).activate(5, 2, 1, false);
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    assert!(h.run(session.pump(&mut io, |_| {})).unwrap());
    assert!(matches!(
        h.run(session.transmit(&mut io, 0, &[1, 2, 3], |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Credit,
            ..
        })
    ));
    assert!(session.controller().must_reset());
}
#[test]
fn unsolicited_reset_and_invalid_credits() {
    for (tag, data, error) in [
        (Tag::Notification(op::RESET), &[1, 0][..], Fault::Reset),
        (
            Tag::Notification(op::CREDITS),
            &[1, 16, 2][..],
            Fault::Wire(nci::Error::Header),
        ),
        (
            Tag::Notification(op::CREDITS),
            &[1, 1, 255][..],
            Fault::Wire(nci::Error::Credit),
        ),
        (Tag::Response(op::SELECT), &[0][..], Fault::Response),
    ] {
        let (h, mut ctrl, mut bus) = fixture(3);
        peer(&mut bus).queue(tag, data);
        let mut notes = [0; 16];
        let mut session = ctrl.session(&mut notes).unwrap();
        let mut buf = [0; 258];
        let mut port = Port::new(&mut bus, &h, &mut buf);
        assert_eq!(h.run(session.pump(&mut port, |_| {})), Err(error.into()));
        assert_eq!(
            h.run(session.pump(&mut port, |_| {})),
            Err(Invalid::Interrupted.into())
        );
        drop(session);
        assert!(ctrl.must_reset());
    }
}
#[test]
fn interrupt_and_gated_worker() {
    let (h, mut ctrl, mut bus) = fixture(3);
    let mut scratch = [0; 258];
    let mut notes = [0; 16];
    let mut session = ctrl.session(&mut notes).unwrap();
    let mut g = Pads::default();
    let irq = IrqHandle {
        data: Line {
            pin: Pin::Data,
            active_low: false,
        },
        pidle: None,
    };
    session.suspend(&g, &h, irq).unwrap();
    assert_eq!(session.controller().state(), State::Suspended);
    session.on_irq(Event::Ready).unwrap();
    let tag = Tag::Notification(0xf05);
    peer(&mut bus).fragment(tag, true, &[1]);
    peer(&mut bus).fragment(tag, false, &[2]);
    g.ready = true;
    assert!(session.resume(&g, &h, irq).unwrap());
    g.ready = false;
    assert!(
        !h.run(session.pump(
            &mut Port::new(&mut bus, &h, &mut scratch).line(&g, irq.data),
            |_| panic!()
        ))
        .unwrap()
    );
    g.ready = true;
    {
        let mut port = Port::new(&mut bus, &h, &mut scratch).line(&g, irq.data);
        assert!(h.run(session.pump(&mut port, |_| panic!())).unwrap());
        assert_eq!(session.suspend(&g, &h, irq), Err(Invalid::Pending.into()));
        let mut seen = false;
        assert!(
            h.run(session.pump(&mut port, |p| {
                assert_eq!(p.payload, [1, 2]);
                seen = true;
            }))
            .unwrap()
        );
        assert!(seen);
    }
    g.ready = false;
    assert!(!session.resample(&g, irq).unwrap());
    assert_eq!(session.controller().power(), st21nfc::wire::Power::Reader);
    session.suspend(&g, &h, irq).unwrap();
}
#[test]
fn cancellation_and_recovery() {
    let (h, mut ctrl, mut bus) = fixture(4);
    peer(&mut bus).inject(Injection::Stall);
    let mut notes = [0; 16];
    let mut session = ctrl.session(&mut notes).unwrap();
    let mut scratch = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    let command = cmd(op::GET_CONFIG, &[1, 2]);
    assert!(
        h.run_within(
            ms(3),
            session.command(&mut io, command, &mut [0; 16], |_| {})
        )
        .is_none()
    );
    assert!(session.controller().must_reset());
    drop(session);
    assert_eq!(
        h.run(ctrl.start_on(&mut io, |_| {})),
        Err(Invalid::Interrupted.into())
    );
    let mut g = Pads::default();
    h.run(ctrl.pulse(
        Line {
            pin: Pin::Reset,
            active_low: true,
        },
        &mut g,
        &h,
    ))
    .unwrap();
    h.run(ctrl.start_on(&mut io, |_| {})).unwrap();
    peer(&mut bus).fragment(Tag::Notification(9), true, &[1]);
    let mut session = ctrl.session(&mut notes).unwrap();
    assert!(
        h.run(session.pump(&mut Port::new(&mut bus, &h, &mut scratch), |_| {}))
            .unwrap()
    );
    drop(session);
    assert!(ctrl.must_reset());
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut bus = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    let mut ctrl = Controller::new(config());
    ctrl.handoff(&h);
    let mut notes = [0; 64];
    let mut session = ctrl
        .adopt(
            nci::Info {
                version: 0x20,
                manufacturer: 2,
                features: 1,
                max_connections: 4,
                routing_size: 1024,
                max_control: 255,
                interfaces: 6,
            },
            None,
            &mut notes,
        )
        .unwrap();
    let mut buf = [0; 258];
    let mut dst = [0; 16];
    let mut io = Port::new(&mut bus, &h, &mut buf);
    {
        let f = session.command(&mut io, cmd(op::SELECT, &[1, 4, 2]), &mut dst, |_| {});
        hw::testing::assert_send(&f);
        println!("command {}", size_of_val(&f));
    }
    {
        let f = session.transmit(&mut io, 0, &[0; 5], |_| {});
        hw::testing::assert_send(&f);
        println!("transmit {}", size_of_val(&f));
    }
    {
        let f = session.pump(&mut io, |_| {});
        hw::testing::assert_send(&f);
        println!("pump {}", size_of_val(&f));
    }
    drop(session);
    {
        let f = ctrl.close(&mut io, st21nfc::Shutdown::Off, |_| {});
        hw::testing::assert_send(&f);
        println!("close {}", size_of_val(&f));
    }
}
#[test]
fn one_hci_packet_before_first_credit() {
    for credit_first in [false, true] {
        let (h, mut ctrl, mut bus) = fixture(32);
        let p = peer(&mut bus);
        let init = [0, 9, 0, 0, 0, 4, 0, 4, 32, 3, 0, 0, 0, 2, 1, 0, 2, 0];
        p.script(
            Script::expect(0xf02, &[2, 1])
                .reply(&[0])
                .notify(op::RESET, &[0xa0]),
        );
        p.script(Script::expect(op::INIT, &[0, 0]).reply(&init));
        // Affected hardware accepts a first packet despite the
        // reported zero. Additional grants are delivered normally.
        p.connection(1, 3, 1, false);
        let mut scratch = [0; 258];
        let mut notes = [0; 64];
        let mut io = Port::new(&mut bus, &h, &mut scratch);
        h.run(ctrl.wake(&mut io, |_| {})).unwrap();
        let mut s = ctrl.session(&mut notes).unwrap();
        assert_eq!(s.connection(1).unwrap().available(), Some(0));
        s.advance_hci().unwrap();
        assert_eq!(s.advance_hci(), Err(Invalid::State.into()));
        if credit_first {
            peer(&mut bus).queue(Tag::Notification(op::CREDITS), &[1, 1, 1]);
            assert!(
                h.run(s.pump(&mut Port::new(&mut bus, &h, &mut scratch), |_| {}))
                    .unwrap()
            );
            assert_eq!(s.connection(1).unwrap().available(), Some(1));
        }
        let mut io = Port::new(&mut bus, &h, &mut scratch);
        h.run(s.transmit(&mut io, 1, &[1], |_| {})).unwrap();
        assert_eq!(s.connection(1).unwrap().available(), Some(0));
        if !credit_first {
            peer(&mut bus).queue(Tag::Notification(op::CREDITS), &[2, 2, 1, 1, 1]);
            assert!(
                h.run(s.pump(&mut Port::new(&mut bus, &h, &mut scratch), |_| {}))
                    .unwrap()
            );
            assert_eq!(s.connection(1).unwrap().available(), Some(0));
        }
        assert_eq!(s.advance_hci(), Err(Invalid::State.into()));
        peer(&mut bus).grant(1, 2);
        h.run(s.transmit(
            &mut Port::new(&mut bus, &h, &mut scratch),
            1,
            &[2, 3, 4, 5],
            |_| {},
        ))
        .unwrap();
        assert_eq!(peer(&mut bus).data, [(1, vec![1]), (1, vec![2, 3, 4, 5])]);
        assert_eq!(peer(&mut bus).invalid, 0);
    }
}
