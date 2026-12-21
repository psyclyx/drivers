//! Hardware reset, interrupted edges and externally coordinated groups.
mod common;
use cs35l41::{Controller, Error, Invalid, State};
use exynos_pinctrl::{Controller as Pins, Group, Pin, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use gpio::Line;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

const GROUP: Group = Group::Peric0;

fn output() -> (Sim<PinModel>, Line<Pin>) {
    let p = Sim::new(PinModel::new(GROUP), DMA_BASE);
    let line = Line {
        pin: GROUP.pin(1, 1).unwrap(),
        active_low: true,
    };
    line.output_checked(&mut Pins::new(p.mmio(), GROUP), false)
        .unwrap();
    (p, line)
}

#[test]
fn interrupted_edges_require_a_complete_pulse() {
    let t = common::config().timeouts;
    for released in [false, true] {
        let (s, mut io, mut c) = common::bring_up();
        assert_eq!(
            s.run(c.start(&mut io, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        let (p, line) = output();
        let mut pins = Pins::new(p.mmio(), GROUP);
        let budget = if released { t.reset + us(1) } else { us(1) };
        assert!(
            s.run_within(budget, c.reset_checked(&mut pins, &s, line))
                .is_none()
        );
        assert_eq!(c.state(), State::Starting);
        assert_eq!(c.stream(), None);
        assert_eq!(c.detected(), None);
        assert_eq!(line.read(&pins).unwrap(), !released);
        assert_eq!(
            s.run(c.start(&mut io, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        let began = s.now();
        s.run(c.reset(&mut pins, &s, line)).unwrap();
        assert_eq!(s.now().since(began), t.reset + t.release);
        assert_eq!(c.state(), State::Reset);
        assert!(!line.read(&pins).unwrap());
        s.run(c.start(&mut io, &s)).unwrap();
    }
}

#[test]
fn one_edge_pair_invalidates_both_amplifiers() {
    let (s, mut io, mut first) = common::bring_up();
    let (t, mut other, mut second) = common::bring_up();
    let (p, line) = output();
    let mut pins = Pins::new(p.mmio(), GROUP);
    s.run(first.reset_checked(&mut pins, &s, line)).unwrap();
    second.after_reset(&s);
    for c in [&first, &second] {
        assert_eq!(c.state(), State::Reset);
        assert_eq!(c.stream(), None);
        assert_eq!(c.detected(), None);
    }
    s.run(first.start(&mut io, &s)).unwrap();
    t.run(second.start(&mut other, &t)).unwrap();
}

fn exercise(plan: &Removal) -> cs35l41::Result<()> {
    let (p, line) = output();
    let mut pins = Pins::new(Faulty::new(p.mmio(), plan), GROUP);
    let (s, mut io, mut c) = common::world();
    let r = s
        .run_within(ms(50), c.reset_checked(&mut pins, &s, line))
        .expect("reset deadline");
    if r.is_err() {
        assert_eq!(c.state(), State::Failed);
        assert_eq!(
            s.run(c.start(&mut io, &s)),
            Err(Error::Invalid(Invalid::State))
        );
    } else {
        assert_eq!(c.state(), State::Reset);
        assert!(!line.read(&Pins::new(p.mmio(), GROUP)).unwrap());
        assert_eq!(audit::fences(&p.records(), PINCTRL).count(), 0);
        assert_eq!(audit::sync(&p.records(), PINCTRL).count(), 0);
    }
    r
}

#[test]
fn reset_removal() {
    let all = Removal::after(u64::MAX);
    exercise(&all).unwrap();
    println!("{} reset accesses", all.accesses());
    for k in 0..all.accesses() {
        assert_eq!(exercise(&Removal::after(k)), Err(Error::Gone), "k={k}");
    }
}

#[test]
fn reset_futures_are_send() {
    let mut pins = Pins::new(ZeroMmio, GROUP);
    let line = Line {
        pin: GROUP.pin(1, 1).unwrap(),
        active_low: true,
    };
    let mut c = Controller::new(common::config()).unwrap();

    let raw = c.reset(&mut pins, &NopHal, line);
    assert_send(&raw);
    println!("reset {}", size_of_val(&raw));
    drop(raw);
    let checked = c.reset_checked(&mut pins, &NopHal, line);
    assert_send(&checked);
    println!("reset_checked {}", size_of_val(&checked));
}
