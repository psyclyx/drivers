//! `probe`'s audits over the driver: the fence and sync auditors over
//! attach, enable and the clockevent path, and a surprise-removal sweep
//! that takes the block away after every access of attach and enable.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hpet::{Capabilities, Config, Controller, Result, TimerCaps, Trigger};
use hpet_model::{HpetModel, ModelConfig};
use hw::error::Kind;
use probe::fault::{Faulty, GoneAfter, Plan};
use sim::{DMA_BASE, Sim};

/// Run `fut` under `sim`, failing if it is still pending after `limit` of
/// virtual time: a wait that never sees the block gone would spin here.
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

/// What attach and enable leave behind: everything the controller read.
type Up = (Capabilities, u64, u32, Vec<(u32, TimerCaps)>);

/// Attach and enable over any register block.
fn up<M: hw::Mmio>(sim: &S, regs: M) -> Result<Up> {
    let mut ctrl = Controller::new(regs, Config::LINUX)?;
    run_within(sim, ms(100), ctrl.enable(sim))?;
    let timers = (0..ctrl.caps().timers)
        .map(|n| {
            let cfg = ctrl.boot_timer_cfg(n).unwrap().raw();
            (cfg, ctrl.timer_caps(n).unwrap())
        })
        .collect();
    Ok((
        *ctrl.caps(),
        ctrl.frequency_hz(),
        ctrl.boot_cfg().raw(),
        timers,
    ))
}

fn sim() -> S {
    Sim::new(HpetModel::new(ModelConfig::default()), DMA_BASE)
}

#[test]
fn bring_up_and_clockevents_pass_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut t0 = timer(&sim, &ctrl, 0);
    t0.set_trigger(Trigger::Level);
    t0.set_state_oneshot();
    t0.set_next_event(100_000).unwrap();
    sim.advance(ms(2));
    assert!(t0.take_irq());
    sim.run(t0.set_state_periodic(&sim, 1_000_000)).unwrap();
    t0.shutdown();
    ctrl.disable(&sim);
    let t = sim.records();
    let map = hpet::regs::HPET;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

fn faulty(sim: &S, plan: impl Plan) -> Faulty<sim::SimMmio<HpetModel>, impl Plan> {
    Faulty::new(sim.mmio(), plan)
}

/// The block leaves after `k` accesses, for every `k` attach and enable
/// make: both fail with `Gone` (never a timeout, a panic or capabilities
/// decoded from all ones) or, when only trailing writes were lost, return
/// what the intact block returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    let s = sim();
    let m = faulty(&s, ());
    let clean = up(&s, &m).unwrap();
    let n = m.accesses();
    assert!(n > 20, "{n}");
    let mut oks = 0;
    for k in 0..=n {
        let s = sim();
        let m = faulty(&s, GoneAfter { accesses: k });
        match up(&s, &m) {
            Ok(v) => {
                assert_eq!(v, clean, "k = {k}: Ok with a different result");
                oks += 1;
            }
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
        }
    }
    // Only the trailing legacy-routing read-modify-write can be lost
    // unnoticed.
    assert!(oks <= 3, "{oks} of {n} unnoticed");
}
