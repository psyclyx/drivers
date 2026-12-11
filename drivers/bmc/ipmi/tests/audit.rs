//! `probe`'s audits over the driver: the fence and sync auditors over
//! detection and a few transactions on KCS and BT, and a surprise-removal
//! sweep that takes the interface away after every access of bring-up.

mod common;

use core::fmt::Debug;
use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hw::error::Kind;
use ipmi::Result;
use ipmi::ctrl::Interface;
use ipmi::wire::{BtCapabilities, DeviceId, Request};
use ipmi_model::{BtModel, KcsModel, ModelConfig};
use probe::Record;
use probe::fault::{Faulty, GoneAfter};
use sim::{DMA_BASE, Device, Sim};

/// Run `fut` under `sim`, failing if it is still pending after `limit` of
/// virtual time: a wait that never sees the device gone would spin here.
fn run_within<D: Device, F: Future>(sim: &Sim<D>, limit: Duration, fut: F) -> F::Output {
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

/// How long a departed interface may take to be reported: a few state
/// machine ticks, never the transaction bound.
const GONE_WITHIN: Duration = Duration::from_millis(5);

/// KCS bring-up: attach, `si_detect`'s Get Device ID, then Get Self Test
/// Results.
fn kcs_up<M: hw::Mmio>(sim: &KSim, m: M) -> Result<(DeviceId, [u8; 2])> {
    let mut k = Interface::kcs(m, fast())?;
    let limit = fast().transaction_bound() * 4;
    let id = run_within(sim, limit, k.identify(sim))?;
    let mut buf = [0u8; 16];
    let st = run_within(
        sim,
        limit,
        k.command(sim, &Request::GET_SELF_TEST_RESULTS, &mut buf),
    )?;
    Ok((id, [st[0], st[1]]))
}

/// BT bring-up: attach, `bt_detect` (`reset_flags`, Get Device ID), the
/// capabilities.
fn bt_up<M: hw::Mmio>(sim: &BSim, m: M) -> Result<(DeviceId, BtCapabilities)> {
    let mut b = Interface::bt(m, fast())?;
    let limit = fast().transaction_bound() * 4;
    let id = run_within(sim, limit, b.identify(sim))?;
    let caps = run_within(sim, limit, b.read_bt_capabilities(sim))?;
    Ok((id, caps))
}

fn kcs_sim() -> KSim {
    Sim::new(KcsModel::new(ModelConfig::default()), DMA_BASE)
}
fn bt_sim() -> BSim {
    Sim::new(BtModel::new(ModelConfig::default()), DMA_BASE)
}

#[test]
fn kcs_and_bt_pass_the_fence_and_sync_audits() {
    let sim = kcs_sim();
    kcs_up(&sim, sim.mmio()).unwrap();
    let t = sim.records();
    let map = ipmi::regs::kcs_map::KCS;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
    let sim = bt_sim();
    bt_up(&sim, sim.mmio()).unwrap();
    let t = sim.records();
    let map = ipmi::regs::bt_map::BT;
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

/// One run of `up` with the device gone after `k` accesses (`None`:
/// never): the result, the accesses made, and how long after the last
/// access that reached the device the run ended.
fn gone_run<D: Device, T>(
    new: fn() -> Sim<D>,
    up: impl Fn(&Sim<D>, &Faulty<sim::SimMmio<D>, GoneAfter>) -> Result<T>,
    k: Option<u64>,
) -> (Result<T>, u64, Duration) {
    let sim = new();
    let m = Faulty::new(
        sim.mmio(),
        GoneAfter {
            accesses: k.unwrap_or(u64::MAX),
        },
    );
    let r = up(&sim, &m);
    let last = sim
        .records()
        .iter()
        .rev()
        .find(|s| matches!(s.record, Record::Mmio(_) | Record::Port(_)))
        .map_or(hw::Instant::ZERO, |s| s.at);
    (r, m.accesses(), sim.now().since(last))
}

/// For every `k` a clean run makes: `Gone` within [`GONE_WITHIN`] of the
/// device leaving (never a timeout, a protocol fault, a panic or garbage),
/// or what the intact interface returned.
///
/// Findings it pinned: a departed KCS or BT interface was retried out to
/// the transaction bound (all ones reads as an error state); a BT response
/// read from a departed interface came back as completion code 0xff.
fn sweep<D: Device, T: PartialEq + Debug>(
    new: fn() -> Sim<D>,
    up: impl Fn(&Sim<D>, &Faulty<sim::SimMmio<D>, GoneAfter>) -> Result<T>,
) {
    let (clean, n, _) = gone_run(new, &up, None);
    let clean = clean.unwrap();
    assert!(n > 20, "{n}");
    for k in 0..=n {
        let (r, _, after) = gone_run(new, &up, Some(k));
        match r {
            Ok(v) => assert_eq!(v, clean, "k = {k}: Ok with a different result"),
            Err(e) => {
                assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}");
                assert!(after <= GONE_WITHIN, "k = {k}: Gone only after {after:?}");
            }
        }
    }
}

#[test]
fn kcs_gone_after_every_access_of_bring_up_is_gone() {
    sweep(kcs_sim, |s, m| kcs_up(s, m));
}

#[test]
fn bt_gone_after_every_access_of_bring_up_is_gone() {
    sweep(bt_sim, |s, m| bt_up(s, m));
}
