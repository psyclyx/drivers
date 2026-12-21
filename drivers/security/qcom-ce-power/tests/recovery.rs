//! Cancellation, rollback and rejected or lost provider replies.
use clock::Demand;
use hw::{
    Kind,
    time::{ms, us},
};
use qcom_ce_power::{
    Client, Clock, Clocks, Config, Controller, Error, Fault, Invalid, Line, Order, Recovery, State,
    Vote, plan::HOST,
};
use qcom_ce_power_model::{Fault as Inject, Model, ModelConfig, Port};
use sim::{DMA_BASE, FlatRegs, Sim};
type Engine = Controller<u16>;
fn policy(order: Order) -> Config<u16> {
    let mut cfg = Config::host(Clocks::branches(Clock::rate(3, 720), 4, 5));
    if order != Order::Secure {
        cfg.clocks.source = Some(Clock::rate(2, 400));
    }
    cfg.order = order;
    cfg
}
async fn step(h: &Sim<FlatRegs>, c: &mut Engine, m: &mut Model) -> qcom_ce_power::Result<()> {
    match c.pending().unwrap() {
        Vote::Clock(_) => c.clock(m, &mut Port, h).await,
        Vote::Path(_) => c.path(m, &mut Port, h).await,
    }
}
fn interrupt(order: Order, enabling: bool, at: usize, inject: Option<Inject>, how: Recovery) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Engine::new(policy(order)).unwrap();
    let mut m = Model::new(ModelConfig {
        ack: ms(1),
        remove: None,
    });
    let user = Client::new(0).unwrap();
    c.acquire(&h, user).unwrap();
    if !enabling {
        h.run(m.apply(&h, &mut c)).unwrap();
        c.release(&h, user).unwrap();
    }
    for _ in 0..at {
        h.run(step(&h, &mut c, &mut m)).unwrap();
    }
    let current = match c.pending().unwrap() {
        Vote::Clock(gate) => match gate.id {
            2 => Line::Source,
            3 => Line::Core,
            4 => Line::Interface,
            5 => Line::Bus,
            _ => unreachable!(),
        },
        Vote::Path(_) => Line::Path,
    };
    if let Some(fault) = inject {
        m.inject(fault);
        let reason = if fault == Inject::Lost {
            Kind::Timeout
        } else {
            Kind::Device
        };
        let expected = if current == Line::Path {
            Fault::Path(reason)
        } else {
            Fault::Clock(current, reason)
        };
        assert_eq!(
            h.run(step(&h, &mut c, &mut m)),
            Err(Error::Device(expected))
        );
        assert_eq!(c.state(), State::Failed);
    } else {
        assert!(h.run_within(us(200), step(&h, &mut c, &mut m)).is_none());
        assert_eq!(c.state(), State::Applying);
    }
    assert_eq!(c.granted(current), None);
    assert_eq!(c.held(user), !enabling);
    assert!(!c.ready(user));
    assert_eq!(c.pending(), None);
    assert_eq!(c.tick(&h), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(c.acquire(&h, user), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(c.release(&h, user), Err(Error::Invalid(Invalid::Busy)));
    c.recover(&h, how).unwrap();
    let on = enabling == (how == Recovery::Apply);
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(c.state(), if on { State::Running } else { State::Stopped });
    assert_eq!(c.granted(current), Some(on));
    assert_eq!(c.ready(user), on);
    if on {
        assert_eq!(m.path(), HOST);
        assert_eq!(m.clock(3), Demand::Rate(720));
        assert_eq!(m.clock(4), Demand::Gate);
        assert_eq!(m.clock(5), Demand::Gate);
        assert_eq!(
            m.clock(2),
            if order == Order::Secure {
                Demand::Off
            } else {
                Demand::Rate(400)
            }
        );
    } else {
        assert!(m.idle());
    }
}
#[test]
fn every_failure_boundary() {
    for order in [Order::Host, Order::BusFirst, Order::Secure] {
        for on in [true, false] {
            let n = if order == Order::Secure { 4 } else { 5 };
            for at in 0..n {
                for fault in [None, Some(Inject::Reject), Some(Inject::Lost)] {
                    for how in [Recovery::Restore, Recovery::Apply] {
                        interrupt(order, on, at, fault, how);
                    }
                }
            }
        }
    }
}
#[test]
fn interrupted_rollback_preserves_both_unconfirmed_votes() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Engine::new(policy(Order::Secure)).unwrap();
    let mut m = Model::default();
    let user = Client::new(3).unwrap();
    c.acquire(&h, user).unwrap();
    for _ in 0..2 {
        h.run(step(&h, &mut c, &mut m)).unwrap();
    }
    m.inject(Inject::Lost);
    assert!(h.run(step(&h, &mut c, &mut m)).is_err());
    c.recover(&h, Recovery::Restore).unwrap();
    m.inject(Inject::Lost);
    assert!(h.run(step(&h, &mut c, &mut m)).is_err());
    assert_eq!(c.granted(Line::Interface), None);
    assert_eq!(c.granted(Line::Core), Some(true));
    assert_eq!(c.granted(Line::Bus), None);
    c.recover(&h, Recovery::Apply).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    let off = |id| {
        Vote::Clock(Clock {
            id,
            demand: Demand::Off,
        })
    };
    assert_eq!(&m.trace[3..], [off(4), off(4), off(3), off(5)]);
    assert!(m.idle());
}
#[test]
fn deadline_survives_failed_withdrawal() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut cfg = policy(Order::Secure);
    cfg.delay = ms(1);
    let mut c = Engine::new(cfg).unwrap();
    let mut m = Model::default();
    let user = Client::new(3).unwrap();
    c.acquire(&h, user).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    c.release(&h, user).unwrap();
    let due = c.deadline();
    h.advance(ms(2));
    c.tick(&h).unwrap();
    m.inject(Inject::Lost);
    assert!(h.run(m.apply(&h, &mut c)).is_err());
    c.recover(&h, Recovery::Restore).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(c.deadline(), due);
    assert_eq!(c.state(), State::Idle);
    c.tick(&h).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert!(m.idle());
}
#[test]
fn loss_marks_all_aliased_lines_uncertain() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Engine::new(Config::secure(Clocks::branches(Clock::gate(9), 9, 9))).unwrap();
    let mut m = Model::default();
    c.acquire(&h, Client::new(1).unwrap()).unwrap();
    m.inject(Inject::Lost);
    assert!(h.run(m.apply(&h, &mut c)).is_err());
    for line in [Line::Core, Line::Interface, Line::Bus] {
        assert_eq!(c.granted(line), None);
    }
    c.recover(&h, Recovery::Restore).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert!(m.idle());
    assert_eq!(m.trace.len(), 2);
}
