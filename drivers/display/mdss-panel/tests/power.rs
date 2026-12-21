//! Interrupted startup, retained reset and interrupted shutdown.
use hw::{Kind, time::ms};
use mdss_panel::{
    Controller, Error, Fault, Invalid,
    power::{Delays, Power, Retention, State},
};
use mdss_panel_model::{Reset, config};
use regulator::{
    FixedLevel,
    sequence::{Sequence, Step},
};
use sim::{DMA_BASE, FlatRegs, Sim};

const LINE: gpio::Line<()> = gpio::Line {
    pin: (),
    active_low: true,
};
const DELAYS: Delays = Delays {
    retained_reset: ms(8),
    off_reset: ms(6),
};
const BAD: Error = Error::Invalid(Invalid::State);

#[test]
fn off_after_cancelled_pre_sleep_hold_observes_the_original_deadline() {
    use hw::time::us;
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut cfg = config();
    cfg.off_delay = ms(12);
    let mut b = mdss_panel_model::bus(mdss_panel_model::Chip::Ili7807s);
    let mut panel = Controller::new(&cfg).unwrap();
    let mut reset = Reset::default();
    let mut rails = [FixedLevel(1)];
    let mut p = Power::new(LINE, DELAYS, Sequence::adopt([Step::new(1)]).unwrap());
    panel.handoff(&s);
    s.run(panel.pre_disable(&mut b, &s)).unwrap();
    let start = s.now();
    assert_eq!(s.run_within(us(1), panel.disable(&mut b, &s)), None);
    for cut in [ms(7), us(4998)] {
        assert_eq!(
            s.run_within(
                cut,
                p.unprepare_panel(&mut panel, Retention::Off, &mut reset, &mut (), &s)
            ),
            None
        );
        assert_eq!(reset.levels, []);
        assert_eq!(b.log.len(), 0);
    }
    s.run(p.unprepare_panel(&mut panel, Retention::Off, &mut reset, &mut (), &s))
        .unwrap();
    assert_eq!(s.now().since(start), cfg.off_delay + DELAYS.off_reset);
    assert_eq!(reset.levels, [false]);
    assert_eq!(panel.state(), mdss_panel::State::Stopped);
    s.run(p.off(&mut rails, &mut (), &s)).unwrap();
}

#[test]
fn retained_wake() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = config();
    let mut panel = Controller::new(&cfg).unwrap();
    let mut reset = Reset::default();
    let mut rails = [FixedLevel(1)];
    let mut p = Power::new(LINE, DELAYS, Sequence::adopt([Step::new(1)]).unwrap());
    assert_eq!(p.state(), State::Active);
    assert_eq!(s.run(p.off(&mut rails, &mut (), &s)), Err(BAD));
    s.run(p.unprepare(Retention::Keep, &mut reset, &mut (), &s))
        .unwrap();
    assert_eq!(p.state(), State::Retained);
    assert_eq!(p.held(), 1);
    let start = s.now();
    rails[0].0 = 0;
    s.run(p.pre_prepare(&mut rails, &mut reset, &mut (), &s))
        .unwrap();
    assert_eq!(s.now().since(start), ms(8));
    assert_eq!(p.state(), State::Powered);
    assert_eq!(reset.levels, [false]);
    assert_eq!(
        s.run(p.unprepare(Retention::Keep, &mut reset, &mut (), &s)),
        Err(BAD)
    );
    s.run(p.prepare(&mut panel, &mut reset, &mut (), &s))
        .unwrap();
    assert_eq!(p.state(), State::Active);
    assert_eq!(reset.levels, [false, false, true]);
    assert_eq!(s.now().since(start), ms(13));
    assert_eq!(panel.state(), mdss_panel::State::Prepared);
    s.run(p.unprepare(Retention::Off, &mut reset, &mut (), &s))
        .unwrap();
    assert_eq!(s.now().since(start), ms(19));
    assert_eq!(reset.levels, [false, false, true, false]);
    s.run(p.off(&mut rails, &mut (), &s)).unwrap();
    assert_eq!(p.state(), State::Off);
    assert_eq!(p.held(), 0);
}

#[test]
fn interrupted_transitions() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = config();
    let mut panel = Controller::new(&cfg).unwrap();
    let mut reset = Reset::default();
    let mut rails = [FixedLevel(1)];
    let mut p = Power::new(
        LINE,
        DELAYS,
        Sequence::new([Step {
            after_off: ms(5),
            ..Step::new(1)
        }])
        .unwrap(),
    );
    s.run(p.pre_prepare(&mut rails, &mut reset, &mut (), &s))
        .unwrap();
    let mut transport = ();
    let wake = p.prepare(&mut panel, &mut reset, &mut transport, &s);
    assert_eq!(s.run_within(ms(1), wake), None);
    assert_eq!(p.state(), State::Changing);
    assert_eq!(
        s.run(p.pre_prepare(&mut rails, &mut reset, &mut (), &s)),
        Err(BAD)
    );
    reset.fail = Some(reset.levels.len());
    assert_eq!(
        s.run(p.unprepare(Retention::Off, &mut reset, &mut (), &s)),
        Err(Error::Device(Fault::Gpio))
    );
    assert_eq!(p.state(), State::Changing);
    reset.fail = None;
    s.run(p.unprepare(Retention::Off, &mut reset, &mut (), &s))
        .unwrap();
    assert_eq!(s.run_within(ms(2), p.off(&mut rails, &mut (), &s)), None);
    assert_eq!(p.state(), State::Stopping);
    assert_eq!(p.held(), 1);
    s.run(p.off(&mut rails, &mut (), &s)).unwrap();
    assert_eq!(p.state(), State::Off);
}

#[test]
fn failed_supply() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut reset = Reset::default();
    let mut rails = [FixedLevel(1); 3];
    let mut p = Power::new(
        LINE,
        DELAYS,
        Sequence::new([Step::new(1), Step::new(3), Step::new(1)]).unwrap(),
    );
    assert_eq!(
        s.run(p.pre_prepare(&mut rails, &mut reset, &mut (), &s)),
        Err(Error::Device(Fault::Power(Kind::Unsupported)))
    );
    assert_eq!(p.held(), 2);
    s.run(p.unprepare(Retention::Off, &mut reset, &mut (), &s))
        .unwrap();
    s.run(p.off(&mut rails, &mut (), &s)).unwrap();
    assert_eq!(p.held(), 0);
}

#[test]
fn futures() {
    let mut rails = [FixedLevel(1)];
    let mut reset = Reset::default();
    let mut transport = ();
    let mut p = Power::new(LINE, DELAYS, Sequence::new([Step::new(1)]).unwrap());
    let f = p.pre_prepare(&mut rails, &mut reset, &mut transport, &hw::NopHal);
    hw::testing::assert_send(&f);
    println!("pre_prepare {}", size_of_val(&f));
}

#[test]
fn off_after_cancelled_preparation_observes_last_reset_edge() {
    let cfg = config();
    for (cut, hold) in [(1, 2), (3, 5)] {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut panel = Controller::new(&cfg).unwrap();
        let mut reset = Reset::default();
        let mut rails = [FixedLevel(1)];
        let mut p = Power::new(LINE, DELAYS, Sequence::new([Step::new(1)]).unwrap());
        s.run(p.pre_prepare(&mut rails, &mut reset, &mut (), &s))
            .unwrap();
        let start = s.now();
        assert_eq!(
            s.run_within(ms(cut), p.prepare(&mut panel, &mut reset, &mut (), &s)),
            None
        );
        let edges = reset.levels.len();
        assert_eq!(
            s.run(p.unprepare_panel(&mut panel, Retention::Keep, &mut reset, &mut (), &s)),
            Err(BAD)
        );
        assert_eq!(
            s.run_within(
                hw::time::us(500),
                p.unprepare_panel(&mut panel, Retention::Off, &mut reset, &mut (), &s)
            ),
            None
        );
        assert_eq!(reset.levels.len(), edges);
        s.run(p.unprepare_panel(&mut panel, Retention::Off, &mut reset, &mut (), &s))
            .unwrap();
        assert_eq!(s.now().since(start), ms(hold) + DELAYS.off_reset);
        assert_eq!(reset.levels.last(), Some(&false));
        assert_eq!(panel.state(), mdss_panel::State::Stopped);
        s.run(p.off(&mut rails, &mut (), &s)).unwrap();
        assert_eq!(p.held(), 0);
    }
}
