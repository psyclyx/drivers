//! Quiescent power transitions, independent shutdown and cancellation.
use camera_ctrl::{
    Error, Fault, Invalid, Result,
    power::{Action, Ports, Progress, Sequence, State, Step},
};
use clock::{Demand, Provider};
use core::cell::RefCell;
use gpio::{Line, Output};
use hw::{Diag, Kind, Sleep, time::us, wait::delay};
use proptest::prelude::*;
use regulator::Level;
use sim::{DMA_BASE, FlatRegs, Sim};
use std::rc::Rc;

type Op = Action<u16, u8>;
type Entry = Step<u16, u8>;
type Plan<'a> = Sequence<'a, u16, u8>;
const RESET: Line<u8> = Line {
    pin: 3,
    active_low: true,
};
const MCLK: Op = Action::Clock(7, Demand::Rate(24_000_000));
const OFF: Op = Action::Clock(7, Demand::Off);
const RAIL: Op = Action::Supply(0);
const DOMAIN: Op = Action::ClockDomain;
const UP: [Op; 6] = [
    Action::Drive(RESET, true),
    RAIL,
    DOMAIN,
    MCLK,
    Action::Supply(1),
    Action::Drive(RESET, false),
];
const DOWN: [Op; 5] = [
    Action::Drive(RESET, true),
    OFF,
    DOMAIN,
    RAIL,
    Action::Supply(1),
];
fn entry(op: Op) -> Entry {
    Step::new(op).settle(us(10))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Event {
    Rail(u8, u16),
    Pin(u8, bool),
    Clock(u16, Demand),
}
#[derive(Default)]
struct Log {
    calls: Vec<Event>,
    fail: Option<(usize, Kind)>,
}
#[derive(Clone)]
struct Port(u8, Rc<RefCell<Log>>);
impl Port {
    async fn apply(
        &self,
        h: &(impl Sleep + ?Sized),
        event: Event,
    ) -> core::result::Result<(), Kind> {
        let i = {
            let mut log = self.1.borrow_mut();
            log.calls.push(event);
            log.calls.len() - 1
        };
        delay(h, us(10)).await;
        if let Some((at, kind)) = self.1.borrow().fail
            && i == at
        {
            return Err(kind);
        }
        Ok(())
    }
}
impl Level for Port {
    type Error = Kind;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        v: u16,
    ) -> core::result::Result<(), Kind> {
        self.apply(h, Event::Rail(self.0, v)).await
    }
}
impl Provider for Port {
    type Id = u16;
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        id: u16,
        d: Demand,
    ) -> core::result::Result<(), Kind> {
        self.apply(h, Event::Clock(id, d)).await
    }
}
impl Output<()> for Port {
    type Pin = u8;
    type Error = Kind;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        pin: u8,
        v: bool,
    ) -> core::result::Result<(), Kind> {
        self.apply(h, Event::Pin(pin, v)).await
    }
}

struct World {
    s: Sim<FlatRegs>,
    log: Rc<RefCell<Log>>,
    rails: usize,
}
impl Default for World {
    fn default() -> Self {
        Self {
            s: Sim::new(FlatRegs::new(0), DMA_BASE),
            log: Rc::default(),
            rails: 2,
        }
    }
}
impl World {
    fn run(&self, seq: &mut Plan<'_>, up: bool, limit: u64) -> Option<Result<()>> {
        let port = |n| Port(n, Rc::clone(&self.log));
        let mut ports = Ports {
            supplies: (&mut [port(0), port(1)][..self.rails], &mut ()),
            domain: (&mut port(2), &mut ()),
            clocks: (&mut port(3), &mut ()),
            pins: (&mut port(4), &mut ()),
        };
        self.s.run_within(us(limit), async {
            if up {
                ports.start(seq, &self.s).await
            } else {
                ports.stop(seq, &self.s).await
            }
        })
    }
    fn finish(&self, seq: &mut Plan<'_>, up: bool) -> Result<()> {
        self.run(seq, up, 1000).unwrap()
    }
}

#[test]
fn ordered_start_idempotence_and_independent_shutdown() {
    let w = World::default();
    let (up, down) = (UP.map(entry), DOWN.map(entry));
    let mut seq = Plan::new(&up, &down).unwrap();
    assert_eq!(seq.state(), State::Off);
    for _ in 0..2 {
        w.finish(&mut seq, true).unwrap();
        assert_eq!(seq.state(), State::On);
        assert_eq!(seq.reached(), up.len());
        assert_eq!(seq.pending(), None);
    }
    for _ in 0..2 {
        w.finish(&mut seq, false).unwrap();
        assert_eq!(seq.state(), State::Off);
        assert_eq!(seq.reached(), 0);
    }
    assert_eq!(w.s.now(), hw::Instant::ZERO + us(220));
    assert_eq!(
        w.log.borrow().calls,
        [
            Event::Pin(3, false),
            Event::Rail(0, 1),
            Event::Rail(2, 1),
            Event::Clock(7, Demand::Rate(24_000_000)),
            Event::Rail(1, 1),
            Event::Pin(3, true),
            Event::Pin(3, false),
            Event::Clock(7, Demand::Off),
            Event::Rail(2, 0),
            Event::Rail(0, 0),
            Event::Rail(1, 0)
        ]
    );
}

#[test]
fn preflight_checks_both_scripts_and_all_ports_before_touching_hardware() {
    let (up, down) = (UP.map(entry), DOWN.map(entry));
    assert!(Plan::new(&up, &down[1..]).is_err());
    assert!(Plan::new(&up[2..], &down).is_err());
    let mut wrong = up;
    wrong.swap(2, 3);
    assert!(Plan::new(&wrong, &down).is_err());
    let mut wrong = down;
    wrong.swap(1, 2);
    assert!(Plan::new(&up, &wrong).is_err());
    for bad in [
        RAIL,
        OFF,
        Action::Clock(7, Demand::Rate(0)),
        Action::Clock(8, Demand::Gate),
    ] {
        let mut wrong = up;
        wrong[3] = entry(bad);
        assert!(Plan::new(&wrong, &down).is_err());
    }
    let mut wrong = down;
    wrong[0] = entry(Action::Drive(
        Line {
            active_low: false,
            ..RESET
        },
        false,
    ));
    assert!(Plan::new(&up, &wrong).is_err());
    let mut wrong = down;
    wrong[1] = entry(MCLK);
    assert!(Plan::new(&up, &wrong).is_err());
    let duplicate = [entry(RAIL), entry(RAIL)];
    assert!(Plan::new(&duplicate, &duplicate[..1]).is_err());
    assert!(Plan::new(&duplicate[..1], &duplicate).is_err());
    let mut w = World {
        rails: 1,
        ..World::default()
    };
    let mut seq = Plan::new(&up, &down).unwrap();
    assert_eq!(w.finish(&mut seq, true), Err(Invalid::Power(1).into()));
    assert_eq!(w.log.borrow().calls.len(), 0);
    w.rails = 2;
    w.finish(&mut seq, true).unwrap();
    w.rails = 1;
    assert_eq!(w.finish(&mut seq, false), Err(Invalid::Power(1).into()));
    assert_eq!(seq.state(), State::On);
    w.rails = 2;
    w.finish(&mut seq, false).unwrap();
}

#[test]
fn interrupted_provider_or_settling_delay_resumes_at_each_boundary() {
    for starting in [true, false] {
        let n = if starting { UP.len() } else { DOWN.len() };
        for i in 0..n {
            for settling in [false, true] {
                let w = World::default();
                let (up, down) = (UP.map(entry), DOWN.map(entry));
                let mut seq = Plan::new(&up, &down).unwrap();
                if !starting {
                    w.finish(&mut seq, true).unwrap();
                }
                let limit = 20 * i as u64 + if settling { 15 } else { 5 };
                assert_eq!(w.run(&mut seq, starting, limit), None);
                assert_eq!(seq.pending(), Some(Progress { index: i, settling }));
                if !starting {
                    assert_eq!(w.finish(&mut seq, true), Err(Invalid::State.into()));
                }
                w.finish(&mut seq, starting).unwrap();
                w.finish(&mut seq, false).unwrap();
                assert_eq!(seq.state(), State::Off);
                assert_eq!(w.log.borrow().calls.len(), 11 + usize::from(!settling));
            }
        }
    }
}

#[test]
fn failure_and_unwind_skip_unreached_resources() {
    for kind in [Kind::Device, Kind::Gone] {
        let w = World::default();
        let (up, down) = (UP.map(entry), DOWN.map(entry));
        let mut seq = Plan::new(&up, &down).unwrap();
        w.log.borrow_mut().fail = Some((2, kind));
        let error = if kind == Kind::Gone {
            Error::Gone
        } else {
            Fault::Power { step: 2, kind }.into()
        };
        assert_eq!(w.finish(&mut seq, true), Err(error));
        assert_eq!(seq.reached(), 3);
        w.log.borrow_mut().fail = None;
        w.finish(&mut seq, false).unwrap();
        assert_eq!(
            &w.log.borrow().calls[3..],
            &[Event::Pin(3, false), Event::Rail(2, 0), Event::Rail(0, 0)]
        );
    }
}

#[test]
fn unwind_waits_for_a_partially_settled_output() {
    let w = World::default();
    let (up, down) = (UP.map(entry), DOWN.map(entry));
    let mut seq = Plan::new(&up, &down).unwrap();
    assert_eq!(w.run(&mut seq, true, 35), None);
    assert_eq!(w.run(&mut seq, false, 7), None);
    assert_eq!(seq.state(), State::Starting);
    assert_eq!(w.log.borrow().calls.len(), 2);
    w.finish(&mut seq, false).unwrap();
    assert_eq!(w.s.now(), hw::Instant::ZERO + us(92));
    assert_eq!(
        &w.log.borrow().calls[2..],
        &[Event::Pin(3, false), Event::Rail(0, 0)]
    );
}

proptest! {
    #[test]
    fn only_covered_power_prefix_is_unwound(count in 1usize..9,cut in 1u64..180) {
        let up=(0..count).map(|i|entry(Action::Supply(i as u8))).collect::<Vec<_>>();
        let down=up.iter().rev().copied().collect::<Vec<_>>();
        let mut seq=Plan::new(&up,&down).unwrap();
        let w=World::default();
        let port=|n|Port(n,Rc::clone(&w.log));
        let mut rails=(0..count).map(|i|port(i as u8)).collect::<Vec<_>>();
        let mut ports=Ports{
            supplies:(&mut rails,&mut ()), domain:(&mut port(11),&mut ()),
            clocks:(&mut port(12),&mut ()), pins:(&mut port(13),&mut ()),
        };
        let result=w.s.run_within(us(cut),ports.start(&mut seq,&w.s));
        prop_assert!(result.is_none() || result==Some(Ok(())));
        let issued=seq.reached();
        w.s.run(ports.stop(&mut seq,&w.s)).unwrap();
        let calls=&w.log.borrow().calls;
        prop_assert_eq!(calls.len(),2*issued);
        for i in 0..issued{
            prop_assert_eq!(calls[i],Event::Rail(i as u8,1));
            prop_assert_eq!(calls[2*issued-1-i],Event::Rail(i as u8,0));
        }
    }
}
