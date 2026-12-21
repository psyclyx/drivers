//! Access, interruption and removal boundary.
mod common;
use common::{DEVICE, HOST, S, WAKE, clean, config, world};
use dwc3_exynos::{Controller, Error, Result, State, regs};
use dwc3_exynos_model::resources;
use hw::{
    Mmio,
    time::{ms, us},
};
use probe::{Faulty, Record, Removal, audit};
async fn exercise(s: &S, m: &impl Mmio) -> Result<()> {
    let mut c = Controller::new(m, config())?;
    let mut op = resources(s);
    let result = async {
        c.start(s, &mut op, DEVICE).await?;
        c.switch(s, &mut op, Some(HOST)).await?;
        c.restart_pipe(s, &mut op).await?;
        c.suspend(s, &mut op, WAKE).await?;
        c.resume(s, &mut op, false).await?;
        c.stop(s, &mut op).await
    }
    .await;
    if result == Err(Error::Gone) {
        c.release_removed(s, &mut op).await?;
    }
    result
}
#[test]
fn shared_dwc3_register_map() {
    let (s, _) = world();
    s.run(exercise(&s, &s.mmio())).unwrap();
    let log = s.records();
    for item in &log {
        if let Record::Mmio(io) = item.record {
            assert!(
                hw::regmap::lookup(regs::EXYNOS, io.offset).is_some(),
                "{io:?}"
            );
        }
    }
    assert!(audit::fences(&log, regs::EXYNOS).next().is_none());
    assert!(audit::sync(&log, regs::EXYNOS).next().is_none());
    clean(&s);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let remove = Removal::after(k);
        let m = Faulty::new(s.mmio(), &remove);
        let r = s.run_within(ms(10), exercise(&s, &m)).expect("bounded");
        if remove.lost_reads() > 0 {
            assert_eq!(r, Err(Error::Gone), "k={k}");
        } else {
            r.unwrap();
        }
        s.with_device(|m, _| assert!(m.held().is_empty(), "k={k} {:?}", m.held()));
        remove.accesses()
    };
    let n = run(u64::MAX);
    assert!(n > 80);
    for k in 0..=n {
        run(k);
    }
}
#[test]
fn canceled_disconnect_retries_the_delay_without_stopping_transport_twice() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    s.run(c.start(&s, &mut op, DEVICE)).unwrap();
    assert!(
        s.run_within(us(10), c.switch(&s, &mut op, Some(HOST)))
            .is_none()
    );
    assert_eq!(c.state(), State::Configuring);
    let start = s.now();
    s.run(c.stop(&s, &mut op)).unwrap();
    assert!(s.now() >= start + config().timeouts.disconnect);
    clean(&s);
}
#[test]
fn isolated_removal_never_touches_hardware() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    s.run(c.start(&s, &mut op, HOST)).unwrap();
    s.run(c.suspend(&s, &mut op, WAKE)).unwrap();
    s.with_device(|m, _| m.vanish());
    let access = || {
        s.records()
            .iter()
            .filter(|i| matches!(i.record, Record::Mmio(_)))
            .count()
    };
    let n = access();
    s.run(c.release_removed(&s, &mut op)).unwrap();
    assert_eq!(n, access());
    clean(&s);
}
