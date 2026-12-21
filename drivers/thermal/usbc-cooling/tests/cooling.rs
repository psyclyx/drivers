//! Alarm sequencing and cancellation with a delayed contact detector.
use charger::GateMode;
use core::time::Duration;
use hw::{Instant, Kind, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use usbc_cooling::{
    Controller, Demand, Error, Fault, Handoff, Intervals, Invalid, State, Stats, Trip, Update,
};
use usbc_cooling_model::{Operation, Port, Sensor, TEST};
struct Run {
    h: Sim<FlatRegs>,
    port: Port,
    ctl: Controller,
}
impl Run {
    fn new() -> Self {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut ctl = Controller::new(TEST).unwrap();
        ctl.start(&h, Handoff::Open(true)).unwrap();
        Self {
            h,
            ctl,
            port: Port::default(),
        }
    }
    fn tick(&mut self, d: Demand) -> usbc_cooling::Result<Update> {
        self.h
            .run(self.ctl.step(&mut (), &self.h, &mut self.port, d))
    }
    fn status(&mut self, d: Demand) -> State {
        self.tick(d).unwrap().state
    }
    fn next(&mut self) -> Update {
        self.h.advance(self.ctl.next().unwrap().since(self.h.now()));
        self.tick(Demand::Cool).unwrap()
    }
    fn cool(&mut self) {
        assert_eq!(self.status(Demand::Hot), State::Blocked);
        assert_eq!(self.status(Demand::Cool), State::Detecting);
    }
}
#[test]
fn validate_intervals_and_trip() {
    for value in [Duration::ZERO, Duration::MAX] {
        for i in [
            Intervals {
                poll: value,
                ..TEST
            },
            Intervals {
                connected: value,
                ..TEST
            },
            Intervals {
                unplug: value,
                ..TEST
            },
        ] {
            assert!(matches!(
                Controller::new(i),
                Err(Error::Invalid(Invalid::Intervals))
            ));
        }
    }
    assert_eq!(Trip::new(10, 10), Err(Error::Invalid(Invalid::Trip)));
    assert!(Trip::new(i32::MAX, i32::MIN).is_ok());
    let trip = Trip::new(30, 20).unwrap();
    assert_eq!(
        trip.read(&Sensor(Some(15)), 1, Demand::Cool),
        Demand::Unavailable
    );
    assert_eq!(
        trip.read(&Sensor(Some(25)), 0, Demand::Unavailable),
        Demand::Unavailable
    );
    assert_eq!(
        trip.read(&Sensor(Some(20)), 0, Demand::Unavailable),
        Demand::Cool
    );
}
#[test]
fn release_after_strictly_more_than_continuous_unplug() {
    let mut r = Run::new();
    r.h.advance(ms(75));
    assert_eq!(r.status(Demand::Hot), State::Blocked);
    r.h.advance(ms(200));
    assert_eq!(r.status(Demand::Cool), State::Detecting);
    assert_eq!(r.port.mode, GateMode::Detect);
    r.h.advance(ms(9));
    assert_eq!(r.status(Demand::Cool), State::Detecting);
    assert_eq!(r.port.log.len(), 2);
    for expected in [
        State::Waiting,
        State::Detecting,
        State::Waiting,
        State::Detecting,
    ] {
        assert_eq!(r.next().state, expected);
    }
    let stats = Stats {
        to_trip: Some(ms(75)),
        throttled: ms(200),
        clearing: ms(90),
    };
    assert_eq!(
        r.next(),
        Update {
            state: State::Open,
            next: None,
            resumed: Some(stats)
        }
    );
    assert_eq!(r.ctl.stats(), Some(stats));
    assert_eq!(r.tick(Demand::Cool).unwrap().resumed, None);
    assert_eq!(
        r.port
            .log
            .iter()
            .filter(|(_, op)| *op == Operation::Set(GateMode::Open))
            .count(),
        1
    );
}
#[test]
fn positive_connection_can_only_end_detection_early() {
    let mut r = Run::new();
    r.cool();
    r.ctl.connected(Instant::ZERO, false);
    assert_eq!(r.ctl.next(), Some(Instant::ZERO + TEST.connected));
    r.ctl.connected(Instant::ZERO, true);
    r.ctl.connected(Instant::ZERO, false);
    assert_eq!(r.next().state, State::Waiting);
    assert_eq!(r.h.now(), Instant::ZERO);
    assert_eq!(r.port.log.len(), 3);
    r.port.vbus = true;
    for _ in 0..5 {
        assert_eq!(r.next().state, State::Detecting);
        assert_eq!(r.next().state, State::Waiting);
    }
    r.port.vbus = false;
    assert_eq!(r.next().state, State::Detecting);
    assert_eq!(r.next().state, State::Waiting);
    r.ctl.connected(r.h.now(), true);
    r.h.advance(ms(200));
    assert_eq!(r.next().state, State::Detecting);
    assert_eq!(r.next().state, State::Waiting);
    r.port.cc = true;
    assert_eq!(r.next().state, State::Detecting);
    assert_eq!(r.next().state, State::Waiting);
    assert_eq!(r.ctl.stats(), None);
}
#[test]
fn retrip_discards_unplug_and_thermal_clear_times() {
    let mut r = Run::new();
    r.cool();
    assert_eq!(r.next().state, State::Waiting);
    assert_eq!(r.next().state, State::Detecting);
    assert_eq!(r.status(Demand::Unavailable), State::Blocked);
    assert_eq!(r.port.mode, GateMode::Block);
    r.h.advance(ms(100));
    assert_eq!(r.status(Demand::Cool), State::Detecting);
    assert_eq!(r.next().state, State::Waiting);
    assert_eq!(r.status(Demand::Hot), State::Blocked);
    assert_eq!(r.ctl.next(), None);
    assert_eq!(r.status(Demand::Cool), State::Detecting);
    for state in [
        State::Waiting,
        State::Detecting,
        State::Waiting,
        State::Detecting,
        State::Open,
    ] {
        assert_eq!(r.next().state, state);
    }
    assert_eq!(r.ctl.stats().unwrap().throttled, ms(150));
}
#[test]
fn failed_read_and_release_require_new_qualification() {
    for failure in [3, 11] {
        let mut r = Run::new();
        r.port.fault = Some((failure, Kind::Device));
        r.cool();
        let result = loop {
            r.h.advance(r.ctl.next().unwrap().since(r.h.now()));
            match r.tick(Demand::Cool) {
                Ok(update) => assert_ne!(update.state, State::Open),
                Err(e) => break e,
            }
        };
        assert_eq!(result, Error::Device(Fault::Gate(Kind::Device)));
        assert_eq!(r.ctl.state(), State::Blocked);
        assert_eq!(r.port.mode, GateMode::Block);
        assert_eq!(r.ctl.stats(), None);
        assert_eq!(r.ctl.next(), None);
        assert_eq!(r.status(Demand::Cool), State::Detecting);
        assert_eq!(r.next().state, State::Waiting);
    }
}
#[test]
fn removed_gate_is_never_reopened() {
    let mut r = Run::new();
    r.port.fault = Some((1, Kind::Gone));
    assert_eq!(r.tick(Demand::Hot), Err(Error::Gone));
    assert_eq!(r.ctl.state(), State::Failed);
    assert_eq!(r.tick(Demand::Cool), Err(Error::Invalid(Invalid::State)));
    assert_eq!(r.port.log.len(), 1);
    assert_eq!(
        r.h.run(r.ctl.recover(&mut (), &r.h, &mut r.port)),
        Err(Error::Gone)
    );
}
#[test]
fn cancellation_and_stop() {
    let mut r = Run::new();
    r.port.latency = ms(4);
    assert!(
        r.h.run_within(ms(1), r.ctl.step(&mut (), &r.h, &mut r.port, Demand::Hot))
            .is_none()
    );
    assert_eq!(r.ctl.state(), State::Changing);
    assert_eq!(r.tick(Demand::Cool), Err(Error::Invalid(Invalid::State)));
    r.h.run(r.ctl.recover(&mut (), &r.h, &mut r.port)).unwrap();
    assert_eq!(r.ctl.state(), State::Blocked);
    assert_eq!(r.status(Demand::Cool), State::Detecting);
    r.h.run(r.ctl.stop(&mut (), &r.h, &mut r.port)).unwrap();
    assert_eq!(r.port.mode, GateMode::Block);
    assert_eq!(r.ctl.state(), State::Stopped);
    assert_eq!(r.ctl.next(), None);
    r.ctl.start(&r.h, Handoff::Blocked).unwrap();
    assert_eq!(r.ctl.demand(), Demand::Unavailable);
    assert_eq!(r.status(Demand::Cool), State::Detecting);
    assert_eq!(r.next().state, State::Waiting);
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut ctl = Controller::new(TEST).unwrap();
    let mut port = Port::default();
    let mut bus = ();
    {
        let f = ctl.step(&mut bus, &h, &mut port, Demand::Hot);
        hw::testing::assert_send(&f);
        println!("step {}", size_of_val(&f));
    }
    {
        let f = ctl.stop(&mut bus, &h, &mut port);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn thermostat(low in any::<i32>(),high in any::<i32>(),sample in any::<i32>(),previous:bool){
        if let Ok(t)=Trip::new(high,low){
            let held=if previous{Demand::Hot}else{Demand::Cool};
            let expected=sample>=high || (sample>low && previous);
            prop_assert_eq!(t.classify(Some(sample),held).blocked(),expected);
        }else{prop_assert!(high<=low);}
    }
}
