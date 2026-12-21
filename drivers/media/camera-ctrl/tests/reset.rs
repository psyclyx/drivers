//! Register and stream readiness across cold and resumed reset.
mod common;

use camera_ctrl::{Chip, Error, Fault, Invalid, State, sensor::ResetTiming};
use camera_ctrl_model::sensor::Fault as Event;
use common::{imx_setup, imx_table, request, target, world};
use core::time::Duration;
use hw::{
    Instant,
    time::{ms, ns, us},
    wait::delay,
};
use proptest::prelude::*;

const TIMING: ResetTiming = ResetTiming {
    registers: us(417),
    stream: us(1940),
};

#[test]
fn interrupted_id_and_stream_waits_preserve_the_deadlines() {
    let (s, mut bus, mut sensor) = world(Chip::Imx858);
    let table = imx_table(false);
    for state in [State::Attached, State::Stopped] {
        s.run(delay(&s, ms(3)));
        let edge = s.now();
        let registers = edge + TIMING.registers;
        let stream = edge + TIMING.stream;
        target(&mut bus).inject(Event::Reset { registers, stream });
        sensor.after_reset(edge, TIMING).unwrap();
        assert_eq!(sensor.registers_at(), registers);
        assert_eq!(sensor.stream_at(), stream);
        let events = bus.bus.events().len();
        assert!(s.run_within(us(140), sensor.start(&mut bus, &s)).is_none());
        assert_eq!(sensor.state(), state);
        assert_eq!(bus.bus.events().len(), events);
        s.run(sensor.start(&mut bus, &s)).unwrap();
        assert_eq!(s.now(), registers);
        assert_eq!(
            sensor.after_reset(s.now(), TIMING),
            Err(Invalid::State.into())
        );
        s.run(sensor.configure(&mut bus, &s, imx_setup(&table, request().into())))
            .unwrap();
        let events = bus.bus.events().len();
        assert!(
            s.run_within(us(563), sensor.stream_on(&mut bus, &s))
                .is_none()
        );
        assert_eq!(sensor.state(), State::Ready);
        assert!(!target(&mut bus).streaming());
        assert_eq!(bus.bus.events().len(), events);
        s.run(sensor.stream_on(&mut bus, &s)).unwrap();
        assert_eq!(s.now(), stream);
        assert!(target(&mut bus).streaming());
        assert_eq!(
            sensor.after_reset(s.now(), TIMING),
            Err(Invalid::State.into())
        );
        s.run(sensor.stream_off(&mut bus, &s)).unwrap();
        let restart = s.now();
        s.run(sensor.stream_on(&mut bus, &s)).unwrap();
        assert_eq!(s.now(), restart);
        s.run(sensor.stop(&mut bus, &s)).unwrap();
        assert_eq!(target(&mut bus).violation(), None);
    }
}

#[test]
fn stop_and_a_shorter_repeat_cannot_bypass_outstanding_windows() {
    let (s, mut bus, mut sensor) = world(Chip::Imx858);
    let edge = s.now();
    sensor.after_reset(edge, TIMING).unwrap();
    assert!(s.run_within(us(100), sensor.start(&mut bus, &s)).is_none());
    s.run(sensor.stop(&mut bus, &s)).unwrap();
    assert_eq!(bus.bus.events().len(), 0);
    sensor
        .after_reset(
            s.now(),
            ResetTiming {
                registers: us(11),
                stream: us(12),
            },
        )
        .unwrap();
    assert_eq!(sensor.registers_at(), edge + TIMING.registers);
    assert_eq!(sensor.stream_at(), edge + TIMING.stream);
    s.run(sensor.start(&mut bus, &s)).unwrap();
    assert_eq!(s.now(), edge + TIMING.registers);
    s.run(sensor.stop(&mut bus, &s)).unwrap();
    s.run(delay(&s, ms(5)));
    let edge = s.now();
    sensor.after_reset(edge, TIMING).unwrap();
    s.run(sensor.start(&mut bus, &s)).unwrap();
    assert_eq!(s.now(), edge + TIMING.registers);
    s.run(delay(&s, ms(3)));
    let table = imx_table(false);
    s.run(sensor.configure(&mut bus, &s, imx_setup(&table, request().into())))
        .unwrap();
    let before = s.now();
    s.run(sensor.stream_on(&mut bus, &s)).unwrap();
    assert_eq!(s.now(), before);
}

#[test]
fn unrepresentable_deadline_leaves_both_previous_limits_intact() {
    let (s, mut bus, mut sensor) = world(Chip::Imx858);
    sensor.after_reset(s.now(), TIMING).unwrap();
    let old = (sensor.registers_at(), sensor.stream_at());
    for timing in [
        TIMING,
        ResetTiming {
            registers: Duration::MAX,
            stream: us(0),
        },
        ResetTiming {
            registers: ns(5),
            stream: ns(21),
        },
    ] {
        assert_eq!(
            sensor.after_reset(Instant::from_nanos(u64::MAX - 20), timing),
            Err(Invalid::Interval.into())
        );
        assert_eq!((sensor.registers_at(), sensor.stream_at()), old);
    }
    bus.vanish();
    assert_eq!(s.run(sensor.start(&mut bus, &s)), Err(Error::Gone));
    assert_eq!(sensor.after_reset(s.now(), TIMING), Err(Error::Gone));
}

#[test]
fn model_detects_missing_or_incomplete_external_settling() {
    let (s, mut bus, mut sensor) = world(Chip::Imx858);
    target(&mut bus).inject(Event::Reset {
        registers: s.now() + us(3),
        stream: s.now() + us(13),
    });
    assert_eq!(
        s.run(sensor.start(&mut bus, &s)),
        Err(Fault::I2c(i2c::ErrorKind::NoAck).into())
    );
    assert_eq!(
        target(&mut bus).violation(),
        Some("register access before ready")
    );
    assert_eq!(
        sensor.after_reset(s.now(), TIMING),
        Err(Invalid::State.into())
    );

    let (s, mut bus, mut sensor) = world(Chip::Imx858);
    target(&mut bus).inject(Event::Reset {
        registers: s.now(),
        stream: s.now() + ms(1),
    });
    s.run(sensor.start(&mut bus, &s)).unwrap();
    let table = imx_table(false);
    s.run(sensor.configure(&mut bus, &s, imx_setup(&table, request().into())))
        .unwrap();
    s.run(sensor.stream_on(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).violation(), Some("stream before ready"));
    assert!(!target(&mut bus).streaming());
}

proptest! {
    #[test]
    fn setup_counts_towards_stream_readiness(
        registers in 0..4000_u64,stream in 0..10000_u64,
        before in 0..6000_u64,settle in 0..3000_u64,
    ){
        let (s,mut bus,mut sensor)=world(Chip::Imx858);
        let edge=s.now();
        let regs=edge+us(registers);
        let run=edge+us(stream);
        let timing=ResetTiming{registers:us(registers),stream:us(stream)};
        target(&mut bus).inject(Event::Reset{registers:regs,stream:run});
        sensor.after_reset(edge,timing).unwrap();
        s.run(delay(&s,us(before)));
        s.run(sensor.start(&mut bus,&s)).unwrap();
        let start=edge+us(before.max(registers));
        prop_assert_eq!(s.now(),start);
        let table=imx_table(false);
        let mut setup=imx_setup(&table,request().into());
        setup.settle=us(settle);
        s.run(sensor.configure(&mut bus,&s,setup)).unwrap();
        s.run(sensor.stream_on(&mut bus,&s)).unwrap();
        prop_assert_eq!(s.now(),run.max(start+us(settle)));
        prop_assert!(target(&mut bus).streaming());
        prop_assert_eq!(target(&mut bus).violation(),None);
    }
}
