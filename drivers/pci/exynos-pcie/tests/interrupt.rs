//! Cancel before and after each hardware provider effect.
mod common;
use common::{dual, idle, world_with};
use exynos_pcie::{Resource, State, Suspend};
use exynos_pcie_model::{Fault as Inject, ModelConfig, resources};
use hw::time::ms;
use sim::Interruption;

fn exercise(nth: usize, park: bool) -> usize {
    let (s, mut c) = world_with(&dual(), ModelConfig::default());
    let mut cut = Interruption::new(nth);
    let mut op = async |resource, enable| {
        cut.around(|| s.with_device(|m, cx| m.resource(cx.now(), resource, enable)))
            .await
    };
    let result = s.run_within(ms(100), async {
        if park {
            return c.park(&s, &mut op).await;
        }
        s.with_device(|m, _| m.inject(Inject::Training(1)));
        c.start(&s, &mut op).await?;
        c.suspend(&s, &mut op, Suspend::Retain).await?;
        c.resume(&s, &mut op).await?;
        c.suspend(&s, &mut op, Suspend::PowerOff).await?;
        c.resume(&s, &mut op).await?;
        c.stop(&s, &mut op).await
    });
    assert_eq!(cut.hit(), nth != 0);
    if let Some(res) = result {
        assert_eq!(nth, 0);
        res.unwrap();
    } else {
        assert!(cut.hit());
        s.run(c.stop(&s, &mut resources(&s))).unwrap();
    }
    assert_eq!(c.state(), State::Stopped);
    idle(&s);
    cut.count()
}

#[test]
fn interrupted_acquire_retrain_power_off_and_release() {
    for park in [false, true] {
        let n = exercise(0, park);
        assert!(n >= 16);
        println!("provider boundaries {n}");
        for nth in 1..=n {
            exercise(nth, park);
        }
    }
}

#[test]
fn interrupted_clock_release_and_removal_have_no_mmio_retry() {
    let (s, mut c) = world_with(&dual(), ModelConfig::default());
    s.run(c.start(&s, &mut resources(&s))).unwrap();
    let mut op = async |r, on| {
        let ok = s.with_device(|m, cx| m.resource(cx.now(), r, on));
        if r == Resource::Clocks && !on {
            core::future::pending::<()>().await;
        }
        ok
    };
    assert_eq!(s.run_within(ms(100), c.stop(&s, &mut op)), None);
    assert_eq!(c.vote_status(Resource::Clocks), None);
    assert!(c.has(Resource::Clocks));
    s.with_device(|m, _| m.vanish());
    s.run(c.release_removed(&s, &mut resources(&s))).unwrap();
    assert_eq!(c.vote_status(Resource::Clocks), Some(false));
    idle(&s);
}
