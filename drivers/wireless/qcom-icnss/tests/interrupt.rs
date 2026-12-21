//! Cancellation at every platform transition and ownership handoff.
mod common;
use common::*;
use hw::{
    Bound,
    time::{ms, us},
};
use qcom_icnss::{Boot, Controller, Error, Invalid, Rail, Resource, State, Vote};
use qcom_icnss_model::WLAN;
use qmi::wlfw::{MAX_MESSAGE, Mode};
use sim::Interruption;

fn sequence(nth: usize, all_rails: bool) -> usize {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut cfg = config();
    if all_rails {
        cfg.power.rails = [Some(Vote {
            voltage: Some((700_000, 820_000)),
            load: 17,
            settle: us(2),
            unvote: true,
        }); 6];
    }
    let mut c = work.controller(&cfg);
    let mut cut = Interruption::new(nth);
    let completed = s.run_within(ms(1), async {
        let mut action = async |r, on| cut.around(|| p.reconcile(r, on)).await;
        c.start(&mut m, &s, WLAN, &mut action).await.unwrap();
        assert_eq!(
            c.wait_ready(&mut m, &s, &mut action).await.unwrap(),
            Boot::Ready
        );
        c.enable(&mut m, &s, &mut action, &CONFIG, Mode::Mission)
            .await
            .unwrap();
        c.stop(&mut m, &s, &mut action).await.unwrap();
        c.after_reset(&s, &mut action).await.unwrap();
    });
    assert_eq!(completed.is_none(), nth != 0);
    assert_eq!(cut.hit(), nth != 0);
    let grants = p
        .held
        .iter()
        .filter(|r| matches!(r, Resource::Assignment(_)))
        .count();
    assert!(grants <= c.assignments() && c.assignments() <= grants + 1);
    if cut.hit() {
        c.removed(&s);
        s.run(c.after_reset(&s, &mut async |r, on| p.reconcile(r, on)))
            .unwrap();
    }
    assert_eq!(p.held, []);
    assert_eq!(c.state(), State::Stopped);
    assert!(!c.powered());
    assert_eq!(c.assignments(), 0);
    // Repeating reset must never attempt a second physical release.
    s.run(c.after_reset(&s, &mut async |_, _| panic!()))
        .unwrap();
    cut.count()
}

#[test]
fn every_before_and_after_boundary() {
    for (all, expected) in [(false, 56), (true, 168)] {
        let count = sequence(0, all);
        assert_eq!(count, expected);
        for n in 1..=count {
            assert_eq!(sequence(n, all), n);
        }
    }
}

#[test]
fn persistent_enable_revotes_unvoted_constraints_before_mode_change() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut cfg = config();
    cfg.power.always_on = true;
    let mut c = work.controller(&cfg);
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    let mark = p.actions.len();
    s.run(c.enable(
        &mut m,
        &s,
        &mut async |r, on| p.change(r, on),
        &CONFIG,
        Mode::Mission,
    ))
    .unwrap();
    let voltage = Resource::Voltage(Rail::CxMx, 700_000, 820_000);
    let load = Resource::Load(Rail::CxMx, 4000);
    assert_eq!(
        &p.actions[mark..],
        [
            (voltage, true),
            (load, true),
            (load, false),
            (voltage, false)
        ]
    );
    assert!(p.held.contains(&Resource::Supply(Rail::CxMx)));
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
}

#[test]
fn spin_waits_rejected_but_immediate_probes_are_supported() {
    let mut tx = [0; MAX_MESSAGE];
    let mut rx = [0; MAX_MESSAGE];
    let mut cfg = config();
    cfg.timeouts.reply = Bound::new(ms(1), ms(0));
    assert_eq!(
        Controller::<2>::new(&mut tx, &mut rx, cfg).err(),
        Some(Error::Invalid(Invalid::Plan))
    );
    cfg.timeouts.reply = Bound::new(ms(0), ms(0));
    assert!(Controller::<2>::new(&mut tx, &mut rx, cfg).is_ok());
}
