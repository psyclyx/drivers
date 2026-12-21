//! Compressed SlimBus port and dynamic module ownership.
mod common;
use common::{Memory, bt_encoder, bt_link, config, iface, sim};
use hw::time::us;
use q6::{
    Command,
    Direction::{Capture, Playback},
    Layout,
    afe::{
        self,
        offload::{self as bt, Program},
    },
    avcs::modules,
};
use q6audio::{DeviceState, Error, Fault, Invalid, State, Wait, bluetooth::Bluetooth};
use q6audio_model::{Fault as Inject, Model, Port};
const BUSY: Error = Error::Invalid(Invalid::Busy);
const PEER: Error = Error::Invalid(Invalid::Peer);
const NACK: Error = Error::Device(Fault::Status(7));
fn count(m: &Model, opcode: u32) -> usize {
    m.requests
        .iter()
        .filter(|r| r.header.opcode == opcode)
        .count()
}
#[test]
fn playback_and_feedback_across_module_apis() {
    for (core_api, layout) in [
        (4, Layout::Legacy),
        (5, Layout::Instances),
        (6, Layout::Legacy),
    ] {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.attach(q6audio::Config { layout, ..config() });
        s.with_device(|m, _| {
            m.config().core_api = core_api;
            m.config().accepted = true;
        });
        let mut port = Port(&s);
        let mut c = parent.bind(&mut port);
        s.run(c.start(&s)).unwrap();
        let enc = bt_encoder();
        let program =
            Program::encoder(bt_link(Playback, layout), iface().media, &enc, false).unwrap();
        let mut rx = Bluetooth::new(&program);
        let dec = bt::Decoder::LdacFeedback(bt::Feedback {
            enabled: true,
            instance: 0xfabc_0003,
        });
        let input = Program::decoder(bt_link(Capture, layout), iface().media, &dec, None).unwrap();
        let mut tx = Bluetooth::new(&input);
        let dynamic = usize::from(core_api >= 5);
        for _ in 0..2 {
            s.run(rx.start(&s, &mut c)).unwrap();
            assert_eq!(rx.progress(), program.controls().len());
            assert_eq!(rx.endpoint().state(), DeviceState::Running);
            assert_eq!(rx.handles().len(), 2 * dynamic);
            assert!(rx.handles().iter().all(|h| h >> 32 != 0));
            assert_eq!(s.run(rx.start(&s, &mut c)), Err(BUSY));
            s.run(tx.start(&s, &mut c)).unwrap();
            assert_eq!(tx.handles().len(), dynamic);
            assert_eq!(c.channel().owned(), 4);
            s.run(rx.channel_mode(&s, &mut c, 1)).unwrap();
            assert!(s.run(tx.channel_mode(&s, &mut c, 0)).is_err());
            s.with_device(|m, _| {
                assert_eq!(m.modules(), 3 * dynamic);
                assert_eq!(m.running.len(), 2);
                let mode = program.channel_mode(1).unwrap().id();
                let p = rx.endpoint().port().id();
                assert_eq!(
                    m.parameter(apr::service::AFE, p, mode),
                    Some(&[1, 0, 0, 0][..])
                );
                assert_eq!(m.configured[&p][8..10], [3, 0]);
            });
            s.run(tx.close(&s, &mut c)).unwrap();
            s.run(rx.close(&s, &mut c)).unwrap();
            assert_eq!(s.with_device(|m, _| m.modules()), 0);
            assert_eq!(c.channel().owned(), 0);
        }
        assert_eq!(s.with_device(|m, _| count(m, modules::UNLOAD)), dynamic * 4);
        parent.stop(&s).unwrap();
    }
}
#[test]
fn reject_invalid_codec_before_configuring() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let n = s.with_device(|m, _| m.requests.len());
    let mut port = Port(&s);
    let mut c = parent.bind(&mut port);
    let mut bad = bt_encoder();
    let bt::Encoder::Aptx(ref mut custom, _, _) = bad else {
        unreachable!()
    };
    custom.size = 181;
    for (enc, layout) in [(bad, config().layout), (bt_encoder(), Layout::Legacy)] {
        let program =
            Program::encoder(bt_link(Playback, layout), iface().media, &enc, false).unwrap();
        let mut d = Bluetooth::new(&program);
        assert!(s.run(d.start(&s, &mut c)).is_err());
        assert_eq!(d.endpoint().state(), DeviceState::Idle);
        assert_eq!(c.channel().owned(), 0);
        assert_eq!(s.with_device(|m, _| m.requests.len()), n);
    }
}
#[test]
fn modules_wait_for_state_five_and_rejected_load_can_be_retired() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let enc = bt_encoder();
    let p = Program::encoder(
        bt_link(Playback, config().layout),
        iface().media,
        &enc,
        false,
    )
    .unwrap();
    let mut d = Bluetooth::new(&p);
    let mut port = Port(&s);
    s.with_device(|m, _| m.config().state = 1);
    let err = s.run(d.start(&s, &mut parent.bind(&mut port)));
    assert!(matches!(
        err,
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    assert_eq!(parent.state(), State::Running);
    assert_eq!(parent.owned(), 1);
    assert_eq!(d.endpoint().state(), DeviceState::Configured);
    assert_eq!(s.with_device(|m, _| count(m, modules::LOAD)), 0);
    s.with_device(|m, _| {
        m.config().state = 5;
        m.inject_on(modules::LOAD, Inject::Reject(7));
    });
    assert_eq!(s.run(d.start(&s, &mut parent.bind(&mut port))), Err(NACK));
    assert_eq!(d.progress(), 0);
    assert_eq!(d.handles().len(), 0);
    assert_eq!(parent.stop(&s), Err(BUSY));
    s.run(d.close(&s, &mut parent.bind(&mut port))).unwrap();
    assert_eq!(s.with_device(|m, _| count(m, modules::UNLOAD)), 0);
    parent.stop(&s).unwrap();
}

#[test]
fn resume_each_rejected_control_without_reloading() {
    let enc = bt_encoder();
    let p = Program::encoder(
        bt_link(Playback, config().layout),
        iface().media,
        &enc,
        false,
    )
    .unwrap();
    for (i, ctrl) in p.controls().enumerate() {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut link = Port(&s);
        let mut c = parent.bind(&mut link);
        let mut d = Bluetooth::new(&p);
        let op = ctrl.encode(&mut [0; 256]).unwrap().opcode;
        s.with_device(|m, _| m.inject_after(op, 1 + i, Inject::Reject(7)));
        assert_eq!(s.run(d.start(&s, &mut c)), Err(NACK));
        assert_eq!(d.progress(), i);
        let handles = d.handles().to_vec();
        assert_eq!(handles.len(), 2);
        s.with_device(|m, _| m.inject_on(afe::AFE_PORT_CMD_DEVICE_START, Inject::Reject(7)));
        assert_eq!(s.run(d.start(&s, &mut c)), Err(NACK));
        assert_eq!(d.progress(), p.controls().len());
        s.run(d.start(&s, &mut c)).unwrap();
        assert_eq!(d.handles(), handles);
        s.with_device(|m, _| {
            assert_eq!(count(m, op), p.controls().len() + 2);
            assert_eq!(count(m, modules::LOAD), 1);
        });
        s.run(d.close(&s, &mut c)).unwrap();
        parent.stop(&s).unwrap();
    }
}
#[test]
fn retry_stop_and_unload_in_order() {
    let enc = bt_encoder();
    let p = Program::encoder(
        bt_link(Playback, config().layout),
        iface().media,
        &enc,
        true,
    )
    .unwrap();
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut d = Bluetooth::new(&p);
    let mut port = Port(&s);
    s.run(d.start(&s, &mut parent.bind(&mut port))).unwrap();
    let handles = d.handles().to_vec();
    for (op, remaining) in [(afe::AFE_PORT_CMD_DEVICE_STOP, 2), (modules::UNLOAD, 1)] {
        s.with_device(|m, _| m.inject_on(op, Inject::Reject(7)));
        let mut c = parent.bind(&mut port);
        assert_eq!(s.run(d.close(&s, &mut c)), Err(NACK));
        assert!(d.closing());
        assert_eq!(s.run(d.start(&s, &mut c)), Err(BUSY));
        assert!(s.run(d.channel_mode(&s, &mut c, 2)).is_err());
        assert_eq!(d.handles(), handles);
        assert_eq!(c.channel().owned(), remaining);
        assert_eq!(s.with_device(|m, _| m.modules()), 2);
        assert_eq!(parent.stop(&s), Err(BUSY));
    }
    s.run(d.close(&s, &mut parent.bind(&mut port))).unwrap();
    assert!(!d.closing());
    assert_eq!(
        s.with_device(|m, _| count(m, afe::AFE_PORT_CMD_DEVICE_STOP)),
        2
    );
    assert_eq!(s.with_device(|m, _| count(m, modules::UNLOAD)), 2);
    parent.stop(&s).unwrap();
}

#[test]
fn malformed_or_lost_handle_table_requires_reset() {
    for inject in [Inject::Zero, Inject::Payload, Inject::Missing] {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut port = Port(&s);
        let enc = bt_encoder();
        let p = Program::encoder(
            bt_link(Playback, config().layout),
            iface().media,
            &enc,
            false,
        )
        .unwrap();
        let mut d = Bluetooth::new(&p);
        s.with_device(|m, _| m.inject_on(modules::LOAD, inject));
        assert!(s.run(d.start(&s, &mut parent.bind(&mut port))).is_err());
        assert_eq!(parent.state(), State::Failed);
        assert_eq!(s.with_device(|m, _| m.modules()), 2);
        assert_eq!(parent.owned(), 1);
        assert_eq!(d.after_reset(&s, &parent), Err(PEER));
        s.with_device(|m, _| m.reset());
        parent.after_reset(&s).unwrap();
        s.run(parent.bind(&mut port).start(&s)).unwrap();
        assert_eq!(s.run(d.start(&s, &mut parent.bind(&mut port))), Err(PEER));
        d.after_reset(&s, &parent).unwrap();
        s.run(d.start(&s, &mut parent.bind(&mut port))).unwrap();
        s.run(d.close(&s, &mut parent.bind(&mut port))).unwrap();
        parent.stop(&s).unwrap();
    }
}

#[test]
fn cancel_at_each_published_step_then_recover() {
    let enc = bt_encoder();
    let p = Program::encoder(
        bt_link(Playback, config().layout),
        iface().media,
        &enc,
        false,
    )
    .unwrap();
    let op = p.transport().encode(&mut [0; 256]).unwrap().opcode;
    let steps = (0..=p.controls().len()).map(|i| (op, i)).chain([
        (modules::LOAD, 0),
        (afe::AFE_PORT_CMD_DEVICE_START, 0),
        (afe::AFE_PORT_CMD_DEVICE_STOP, 0),
        (modules::UNLOAD, 0),
    ]);
    for (opcode, skip) in steps {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut port = Port(&s);
        let mut d = Bluetooth::new(&p);
        s.with_device(|m, _| m.inject_after(opcode, skip, Inject::Missing));
        assert!(
            s.run_within(us(60), async {
                let mut c = parent.bind(&mut port);
                d.start(&s, &mut c).await.unwrap();
                d.close(&s, &mut c).await.unwrap();
            })
            .is_none()
        );
        assert_eq!(parent.state(), State::Failed);
        assert_eq!(parent.interrupted().unwrap().header.opcode, opcode);
        assert!(s.run(d.close(&s, &mut parent.bind(&mut port))).is_err());
        s.with_device(|m, _| m.reset());
        parent.after_reset(&s).unwrap();
        d.after_reset(&s, &parent).unwrap();
        assert_eq!(d.endpoint().state(), DeviceState::Idle);
        assert_eq!(d.handles().len(), 0);
    }
}
