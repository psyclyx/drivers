//! `probe`'s audits over the driver: the fence and sync auditors over the
//! controller probe and the keyboard and mouse bring-up, and a
//! surprise-removal sweep that takes the controller away after every
//! access of that bring-up.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hw::error::Kind;
use i8042::atkbd::Keyboard;
use i8042::ctrl::{Controller, Probe};
use i8042::psmouse::Mouse;
use i8042::wire::MouseProtocol;
use i8042::{Error, Result};
use i8042_model::{I8042Model, ModelConfig};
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

/// What bring-up returns.
type Up = (Probe, Keyboard, u8, Mouse, MouseProtocol);

/// `i8042_probe`, then `atkbd_connect` and `psmouse_connect`'s cores, over
/// any register block. The steps Linux runs without checking the result
/// (`select_set`, `extensions`, `initialize`) are followed by one that
/// does, so a controller gone during them still surfaces.
async fn up_async<M: hw::Mmio>(sim: &S, ctrl: &mut Controller<M>) -> Result<Up> {
    let probed = ctrl.probe(sim).await?;
    let cfg = *ctrl.config();
    let mut kbd = Keyboard::new(!ctrl.is_direct());
    let mut port = ctrl.kbd_port();
    kbd.probe(sim, &mut port, &cfg, false).await?;
    let set = kbd.select_set(sim, &mut port, &cfg, 2, false).await;
    kbd.reset_state(sim, &mut port, &cfg).await?;
    kbd.activate(sim, &mut port, &cfg).await?;
    let mut mouse = Mouse::new();
    let mut port = ctrl.aux_port(None);
    mouse.reset(sim, &mut port, &cfg).await?;
    mouse.probe(sim, &mut port, &cfg).await?;
    let proto = mouse
        .extensions(sim, &mut port, &cfg, MouseProtocol::Explorer)
        .await;
    mouse.initialize(sim, &mut port, &cfg).await;
    mouse.activate(sim, &mut port, &cfg).await?;
    Ok((probed, kbd, set, mouse, proto))
}

fn up<M: hw::Mmio>(sim: &S, ctrl: &mut Controller<M>) -> Result<Up> {
    run_within(sim, Duration::from_secs(60), up_async(sim, ctrl))
}

fn model() -> S {
    Sim::new(I8042Model::new(ModelConfig::default()), DMA_BASE)
}

fn faulty<P: Plan>(sim: &S, plan: P) -> Faulty<SimMmio<I8042Model>, P> {
    Faulty::new(sim.mmio(), plan)
}

/// The intact run: its result and how many accesses it made.
fn clean() -> (Up, u64) {
    let sim = model();
    let m = faulty(&sim, ());
    let up = up(&sim, &mut Controller::new(&m, fast_cfg())).unwrap();
    (up, m.accesses())
}

fn gone_after(k: u64) -> Result<Up> {
    let sim = model();
    let m = faulty(&sim, GoneAfter { accesses: k });
    up(&sim, &mut Controller::new(&m, fast_cfg()))
}

fn check(k: u64, r: Result<Up>, clean: &Up) {
    match r {
        Ok(v) => assert_eq!(&v, clean, "k = {k}: Ok with a different result"),
        Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
    }
}

#[test]
fn bring_up_passes_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    up(&sim, &mut ctrl).unwrap();
    for _ in 0..4 {
        let _ = ctrl.poll();
    }
    let t = sim.records();
    let map = i8042::regs::I8042;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

/// The controller leaves after `k` accesses, for every `k` the controller
/// probe and the keyboard and mouse bring-up make: bring-up fails with
/// `Gone` (never a PS/2 timeout, a "no device" decoded from all ones, or
/// a panic) or, when only trailing writes were lost, returns what the
/// intact controller returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    let (clean, n) = clean();
    for k in 0..=n {
        check(k, gone_after(k), &clean);
    }
}

#[test]
fn a_controller_gone_before_the_first_access_is_gone() {
    assert_eq!(gone_after(0).map(|_| ()), Err(Error::Gone));
}
