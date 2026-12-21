//! Full wire traffic through a GPIO-level target.
mod common;
use common::*;
use hw::{Kind, time::us};
use proptest::prelude::*;
use spmi::{Data, Peripheral};
use spmi_bitbang::{Address, Controller, Error, Fault, Invalid, State, wire::Command};
use spmi_bitbang_model::{Fault as Inject, Model, ModelConfig, Pin};
use spmi_model::Ram;

#[test]
fn clock_arbitration_and_turnaround() {
    let (s, mut c, mut m) = up();
    let p = page();
    let start = s.now();
    s.run(p.write(&mut c.port(&mut m), &s, 9, &[0xa6])).unwrap();
    assert_eq!(s.now().since(start), us(113));
    assert_eq!(
        &m.levels[..9],
        &[
            Some(true),
            Some(false),
            Some(true),
            None,
            None,
            None,
            None,
            None,
            Some(true)
        ]
    );
    assert_eq!(&m.levels[49..], &[None, None, None]);
    assert_eq!(m.history[0].page, p);
    assert_eq!(m.history[0].offset, 9);
    assert_eq!(m.history[0].opcode, 0x30);
    assert_eq!(m.history[0].bytes, [0xa6]);
    assert!(m.released());
    m.levels.clear();
    let start = s.now();
    assert_eq!(s.run(p.byte(&mut c.port(&mut m), &s, 9)), Ok(0xa6));
    assert_eq!(s.now().since(start), us(111));
    assert_eq!(&m.levels[40..], &[None; 11]);
    assert_eq!(m.history[1].opcode, 0x38);
    assert!(m.released());
    assert_eq!(m.errors, 0);
    assert_eq!(m.aborted, 0);
    c.stop(&mut m, &s).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn simple_and_extended() {
    let (s, mut c, mut m) = up();
    let page = Peripheral::new(3, 0).unwrap();
    m.bus.attach(page, Ram::default());
    for (address, offset, n) in [
        (Address::Register(31), 31, 1),
        (Address::Extended(240), 240, 16),
    ] {
        let src: [u8; 16] = core::array::from_fn(|i| i as u8 ^ 0xe9);
        let mut dst = [0; 16];
        let begin = s.now();
        s.run(
            c.port(&mut m)
                .transaction(&s, 3, address, Data::Write(&src[..n])),
        )
        .unwrap();
        let t = Command::new(3, address, false, n).unwrap().half_periods();
        assert_eq!(s.now().since(begin), us(u64::from(t)));
        let last = m.history.last().unwrap();
        assert_eq!((last.page, last.offset), (page, offset));
        assert_eq!(last.bytes, src[..n]);
        s.run(
            c.port(&mut m)
                .transaction(&s, 3, address, Data::Read(&mut dst[..n])),
        )
        .unwrap();
        assert_eq!(dst[..n], src[..n]);
    }
    assert_eq!(m.errors, 0);
    assert!(m.released());
}
#[test]
fn invalid_before_io() {
    let mut cfg = fast(ModelConfig::default());
    cfg.timeouts.half_period = us(0);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Timing))
    ));
    cfg.timeouts.half_period = us(1);
    cfg.clock = cfg.data;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Wiring))
    ));
    let s = world();
    let mut m = Model::default();
    let mut c = Controller::new(m.config().adapter()).unwrap();
    let p = page();
    assert_eq!(
        s.run(p.byte(&mut c.port(&mut m), &s, 7)),
        Err(Invalid::State.into())
    );
    c.start(&mut m, &s).unwrap();
    assert_eq!(c.start(&mut m, &s), Err(Invalid::State.into()));
    assert_eq!(
        s.run(p.write(&mut c.port(&mut m), &s, 255, &[0; 2])),
        Err(Invalid::Span.into())
    );
    assert_eq!(
        s.run(p.write(&mut c.port(&mut m), &s, 0, &[])),
        Err(Invalid::Span.into())
    );
    assert_eq!(m.levels.len(), 0);
    assert!(m.released());
}
#[test]
fn nack_and_missing_target() {
    let (s, mut c, mut m) = up();
    let p = page();
    m.inject(Inject::Nack);
    assert_eq!(
        s.run(p.write(&mut c.port(&mut m), &s, 9, &[0xff])),
        Err(Fault::Nack.into())
    );
    assert!(!m.history[0].accepted);
    assert_eq!(s.run(p.byte(&mut c.port(&mut m), &s, 9)), Ok(0));
    let missing = Peripheral::new(14, 0x12).unwrap();
    assert_eq!(
        s.run(missing.byte(&mut c.port(&mut m), &s, 9)),
        Err(Fault::Parity(0).into())
    );
    assert_eq!(
        s.run(missing.write(&mut c.port(&mut m), &s, 9, &[0])),
        Err(Fault::Nack.into())
    );
    assert_eq!(c.state(), State::Ready);
    assert_eq!(m.errors, 0);
    assert!(m.released());
}
#[test]
fn bad_frame_does_not_publish_partial_read() {
    let (s, mut c, mut m) = up();
    let p = page();
    let bytes = [0xff, 1, 2, 3, 4, 5, 6, 7];
    s.run(p.write(&mut c.port(&mut m), &s, 0, &bytes)).unwrap();
    let mut dst = [23; 8];
    for i in 0..8 {
        m.inject(Inject::Parity(i));
        let result = s.run(p.read(&mut c.port(&mut m), &s, 0, &mut dst));
        assert_eq!(result, Err(Fault::Parity(i as u8).into()));
        assert_eq!(dst, [23; 8]);
        assert!(m.released());
    }
    s.run(p.read(&mut c.port(&mut m), &s, 0, &mut dst)).unwrap();
    assert_eq!(dst, bytes);
    assert_eq!(m.errors, 0);
    assert_eq!(m.aborted, 0);
}
#[test]
fn gpio_fault_release_and_recovery() {
    let (s, mut c, mut m) = up();
    for pin in [Pin::Data, Pin::Clock] {
        m.inject(Inject::Pad(Some(pin)));
        assert_eq!(
            s.run(page().byte(&mut c.port(&mut m), &s, 0)),
            Err(Fault::Pin(Kind::Device).into())
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.stop(&mut m, &s), Err(Fault::Pin(Kind::Device).into()));
        m.inject(Inject::Pad(None));
        c.recover(&mut m, &s).unwrap();
        assert!(m.released());
        assert_eq!(c.state(), State::Ready);
    }
    m.vanish();
    assert_eq!(
        s.run(page().byte(&mut c.port(&mut m), &s, 0)),
        Err(Error::Gone)
    );
}
#[test]
fn cancellation_before_and_after_publication() {
    for (cut, expected) in [(4, 0), (77, 0), (110, 23)] {
        let (s, mut c, mut m) = up();
        assert_eq!(
            s.run_within(us(cut), page().write(&mut c.port(&mut m), &s, 0, &[23])),
            None
        );
        assert_eq!(c.state(), State::Active);
        assert_eq!(
            s.run(page().byte(&mut c.port(&mut m), &s, 0)),
            Err(Invalid::State.into())
        );
        c.recover(&mut m, &s).unwrap();
        assert!(m.released());
        assert_eq!(s.run(page().byte(&mut c.port(&mut m), &s, 0)), Ok(expected));
    }
}
proptest! {
    #[test]
    fn all_lengths_and_line_polarities(payload in prop::collection::vec(any::<u8>(),1..=8),offset in 0u8..249,invert_data:bool,invert_clock:bool){
        let (s,mut c,mut m)=up_with(ModelConfig{invert_clock,invert_data});
        s.run(page().write(&mut c.port(&mut m),&s,offset,&payload)).unwrap();
        let mut dst=[0;8];
        s.run(page().read(&mut c.port(&mut m),&s,offset,&mut dst[..payload.len()])).unwrap();
        prop_assert_eq!(&dst[..payload.len()],payload);
        prop_assert_eq!(m.errors,0);
        prop_assert!(m.released());
    }
}
