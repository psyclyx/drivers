//! Microcontroller mailbox, event DMA and monitor recovery.
mod common;
use common::{monitor, pending};
use hw::{ByteSource, Window};
use qcom_ipa::{
    Controller, Error, Fault, Invalid, Unsupported, Wait,
    monitor::{Sampling, Sources, Stage, Value},
    uc::{Request, VERSION},
};
use qcom_ipa_model::{
    SRAM,
    fixture::{self as f, UP},
};
#[test]
fn unknown_firmware_and_late_init() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    s.with_device(|m, _| m.boot(0x1234));
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
    c.configure(&s).unwrap();
    assert_eq!(s.run(c.wait_uc(&s)), Err(Unsupported::Firmware.into()));
    // It runs all the same, and a modem must not load it twice.
    assert!(c.uc_loaded() && !c.uc_ready());
    assert_eq!(c.health().unwrap().response, 1);
    assert!(matches!(
        s.run(c.wait_uc(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Handoff,
            ..
        })
    ));
    assert_eq!(
        c.submit_uc(&s, Request::flags(1)),
        Err(Invalid::State.into())
    );
    s.with_device(|m, _| m.boot(VERSION));
    s.run(c.wait_uc(&s)).unwrap();
    assert_eq!(c.health().unwrap().version, VERSION);
}
#[test]
fn timeout_does_not_free_request_slot() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, _) = f::boot(&s, &pipes);
    s.with_device(|m, _| m.inject(qcom_ipa_model::Fault::Hold(true)));
    let req = Request::gate(true);
    pending(c.request_uc(&s, req));
    assert_eq!(c.uc_pending(), Some(req));
    assert!(matches!(
        s.run(c.finish_uc(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    assert_eq!(
        c.submit_uc(&s, Request::flags(7)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.shutdown(&s), Err(Invalid::Busy.into()));
    s.with_device(|m, _| m.reply(2, 6));
    assert_eq!(c.service(&s).unwrap_err(), Fault::Reply(6).into());
    s.with_device(|m, _| m.reply(2, 0x1234_0005));
    assert_eq!(s.run(c.request_uc(&s, req)), Ok(0x1234));
    assert_eq!(c.uc_pending(), None);
    s.with_device(|m, _| assert_eq!(m.firmware.requests, [req]));
}
#[test]
fn empty_channel_retry_and_firmware_fault() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, _) = f::boot(&s, &pipes);
    s.with_device(|m, _| {
        for code in [8, 8, 0, 4] {
            m.inject(qcom_ipa_model::Fault::Status(code));
        }
    });
    s.run(c.channel_empty(&s, UP)).unwrap();
    let req = Request::empty(pipes[2]);
    assert_eq!(req.argument, 0x500);
    s.with_device(|m, _| assert_eq!(m.firmware.requests, [req; 3]));
    assert_eq!(s.run(c.channel_empty(&s, UP)), Err(Fault::Status(4).into()));
    assert_eq!(c.uc_pending(), None);
    s.with_device(|m, _| m.event(1, 0xdec0));
    assert_eq!(c.service(&s), Err(Fault::Uc(0xdec0).into()));
    assert_eq!(c.notifications().event.unwrap().data, 0xdec0);
    s.run(c.notify_fatal(&s)).unwrap();
    assert!(!c.uc_ready());
}
#[test]
fn monitor_ring_backpressure_drain_and_wrap() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, _) = f::boot(&s, &pipes);
    let mut ring = monitor(&s);
    s.run(ring.setup(&mut c, &s)).unwrap();
    assert_eq!(ring.state(), Stage::Live);
    assert_eq!(ring.poll(&s), Ok(None));
    s.with_device(|m, cx| {
        assert_eq!(m.credit(), 144);
        for i in 0..9 {
            assert!(m.monitor(cx, 4, 0, i, 9000 + u64::from(i)));
        }
        assert!(!m.monitor(cx, 4, 0, 10, 0));
    });
    c.service(&s).unwrap();
    assert!(c.notifications().ring);
    for i in 0..9 {
        let v = ring.poll(&s).unwrap().unwrap();
        assert_eq!(v.protocol, 4);
        assert_eq!(v.value, Value::Bandwidth(i, 9000 + u64::from(i)));
    }
    assert_eq!(ring.poll(&s), Ok(None));
    s.with_device(|m, cx| {
        assert!(m.monitor(cx, 4, 1, 1, 0x1_0000_0042));
        assert!(m.monitor(cx, 4, 2, 0x203, 77));
        assert!(m.monitor(cx, 4, 3, 0x203, 99));
    });
    for expected in [
        Value::Quota(1, 0x1_0000_0042),
        Value::Blocked(3, 2, 77),
        Value::Recovered(3, 2, 99),
    ] {
        assert_eq!(ring.poll(&s).unwrap().unwrap().value, expected);
    }
    s.with_device(|m, _| m.producer(3));
    assert_eq!(ring.poll(&s), Err(Fault::Report.into()));
}
#[test]
fn interrupted_monitor_setup_and_sampling() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, _) = f::boot(&s, &pipes);
    let mut ring = monitor(&s);
    s.with_device(|m, _| m.inject(qcom_ipa_model::Fault::Hold(true)));
    pending(ring.setup(&mut c, &s));
    assert_eq!(ring.state(), Stage::Installing);
    assert_eq!(s.run(ring.setup(&mut c, &s)), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        m.inject(qcom_ipa_model::Fault::Hold(false));
        m.reply(2, 12);
    });
    s.run(ring.finish(&mut c, &s)).unwrap();
    let src = Sources {
        protocol: 4,
        interval: 5,
        offsets: &[8, 24, 40, 56],
    };
    for sampling in [
        Sampling::Quota(src, 4000),
        Sampling::Bandwidth(src, &[700, 1200]),
        Sampling::Bandwidth(src, &[]),
    ] {
        s.run(ring.configure(&mut c, &s, sampling)).unwrap();
        let bytes = s.with_device(|m, _| m.firmware.sampling.unwrap());
        assert_eq!(bytes.u32_at(0), 4);
        match sampling {
            Sampling::Quota(_, n) => {
                assert_eq!(bytes.u64_at(4), n);
                assert_eq!(&bytes[12..18], &[4, 5, 8, 0, 24, 0]);
            }
            Sampling::Bandwidth(_, thresholds) => {
                assert_eq!(bytes[46], thresholds.len() as u8);
                assert_eq!(bytes[47], u8::from(thresholds.is_empty()));
                assert_eq!(bytes.u16_at(30), 8);
            }
        }
    }
    assert!(Sampling::Bandwidth(src, &[0; 4]).encode().is_err());
    assert!(
        Sampling::Quota(Sources { interval: 0, ..src }, 7)
            .encode()
            .is_err()
    );
    assert_eq!(Request::add(pipes[5], 3, 10).argument, 0x0a03_0203);
    assert_eq!(Request::remove(pipes[5]).argument, 0x203);
}
