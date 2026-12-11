//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up and the clockevent path, and a surprise-removal sweep that
//! takes the chip away after every access of bring-up.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hw::error::Kind;
use pit::wire::Channel;
use pit::{Config, Controller, Result};
use pit_model::{ModelConfig, PitModel};
use probe::fault::{Faulty, GoneAfter, Plan};
use sim::{DMA_BASE, Sim, SimMmio};

/// Run `fut` under `sim`, failing if it is still pending after `limit` of
/// virtual time: a wait that never sees the device gone would spin here.
fn run_within<F: Future>(sim: &S, limit: Duration, fut: F) -> F::Output {
    let t0 = sim.now();
    let mut fut = pin!(fut);
    sim.run(core::future::poll_fn(|cx| {
        assert!(
            sim.now().since(t0) <= limit,
            "still pending after {limit:?}"
        );
        fut.as_mut().poll(cx)
    }))
}

/// What bring-up returns: the first count and channel 0's read-back.
type Up = (u16, pit::StatusInfo);

/// Bring-up over any register block: the counting check and a read-back,
/// then the periodic tick Linux programs.
fn up<M: hw::Mmio>(sim: &S, pit: &Controller<M>) -> Result<Up> {
    let first = run_within(sim, ms(100), pit.verify_counting(sim, Channel::Ch0))?;
    let status = pit.read_back(Channel::Ch0)?;
    pit.set_periodic(1000)?;
    Ok((first, status))
}

fn faulty(plan: impl Plan) -> (S, Faulty<SimMmio<PitModel>, impl Plan>) {
    let sim = Sim::new(PitModel::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(sim.mmio(), plan);
    (sim, m)
}

#[test]
fn bring_up_and_clockevents_pass_the_fence_and_sync_audits() {
    let (sim, pit) = world(ModelConfig::default());
    up(&sim, &pit).unwrap();
    pit.set_oneshot();
    pit.set_next_event(0x100).unwrap();
    pit.channel2_oneshot_ms(10).unwrap();
    pit.disable();
    let t = sim.records();
    let map = pit::regs::PIT;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

/// The chip leaves after `k` accesses, for every `k` bring-up makes:
/// bring-up fails with `Gone` (never a timeout, a panic or a decoded
/// all-ones status) or, when only trailing writes were lost, returns what
/// the intact chip returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    let (sim, m) = faulty(());
    let clean = up(&sim, &Controller::new(&m, Config::pc())).unwrap();
    let n = m.accesses();
    assert!(n > 6, "{n}");
    for k in 0..=n {
        let (sim, m) = faulty(GoneAfter { accesses: k });
        let r = up(&sim, &Controller::new(&m, Config::pc()));
        match r {
            Ok(v) => assert_eq!(v, clean, "k = {k}: Ok with a different result"),
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
        }
        if k < n - 3 {
            assert!(r.is_err(), "k = {k}: a lost read went unnoticed");
        }
    }
}
