//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up and delivery, and a surprise-removal sweep that takes the
//! distributor and redistributor frames away after every access of
//! bring-up (GICv3 and GICv2).

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use gic::{Distributor, Priorities, Redistributor, Result, Trigger, rdist, v2};
use gic_model::{CPU_IF_BASE, GicModel, ModelConfig, ModelCpuIf, REDIST_BASE, REDIST_STRIDE};
use hw::error::Kind;
use hw::time::ms;
use hw::{DmaBuffer, Mmio, Window};
use probe::fault::{Faulty, GoneAfter, Plan};
use proptest::prelude::*;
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

const SPI: u32 = 40;
const PPI: u32 = 27;

/// Two PEs and 64 SPIs, so the sweep stays short.
fn model() -> ModelConfig {
    ModelConfig {
        cpus: 2,
        it_lines: 1,
        ..ModelConfig::default()
    }
}

fn cfg() -> gic::Config {
    gic::Config {
        timeouts: fast(),
        ..config(model())
    }
}

/// What GICv3 bring-up returns: `GICD_TYPER`, `GICD_IIDR`,
/// `GICD_TYPER2`, the redistributor's offset and `GICR_TYPER`, whether
/// the PPI's trigger stuck, and the SPI's route read back.
type Up = (u32, u32, u32, usize, u64, bool, u64);

/// `gic_init_bases` on PE 1 (the second frame, so the redistributor walk
/// steps): distributor, redistributor, CPU interface, then an SPI
/// configured and routed and a PPI enabled, over any register block.
fn up<M: Mmio>(sim: &S, m: &M) -> Result<Up> {
    let cfg = cfg();
    let mut cpu = gic::CpuInterface::new(ModelCpuIf::new(sim, 1), &cfg);
    cpu.enable_sre()?;
    let dist = Distributor::new(m, cfg)?;
    let prio = Priorities::new(cpu.has_group0(), dist.security_disabled());
    run_within(sim, ms(10), dist.init(sim, &prio, aff(0)))?;
    let region = Window::new(m, REDIST_BASE);
    let off = rdist::find(&region, model().cpus * REDIST_STRIDE, None, false, aff(1))?;
    let rd = Redistributor::new(Window::new(m, REDIST_BASE + off), cfg)?;
    run_within(sim, ms(10), rd.wake(sim))?;
    run_within(sim, ms(10), rd.init(sim, &prio))?;
    cpu.init(prio.group0);
    dist.set_trigger(SPI, Trigger::Edge)?;
    dist.set_priority(SPI, 0x80)?;
    dist.enable(SPI)?;
    run_within(sim, ms(10), dist.route(sim, SPI, aff(1)))?;
    let stuck = rd.set_trigger(PPI, Trigger::Level)?;
    rd.enable(PPI)?;
    Ok((
        dist.typer().0,
        dist.iidr().0,
        dist.typer2().0,
        off,
        rd.typer().0,
        stuck,
        dist.routing(SPI)?,
    ))
}

fn faulty<P: Plan>(model: ModelConfig, plan: P) -> (S, Faulty<SimMmio<GicModel>, P>) {
    let sim = Sim::new(GicModel::new(model), DMA_BASE);
    let m = Faulty::new(sim.mmio(), plan);
    (sim, m)
}

/// One sweep step: gone after `k` of `n` accesses, against `clean`.
fn check<T: PartialEq + core::fmt::Debug, E: Copy + core::fmt::Debug>(
    k: u64,
    n: u64,
    last_read: u64,
    clean: &T,
    r: &core::result::Result<T, E>,
    kind: impl Fn(E) -> Kind,
) {
    match r {
        Ok(v) => assert_eq!(v, clean, "k = {k} of {n}: Ok with a different result"),
        Err(e) => assert_eq!(kind(*e), Kind::Gone, "k = {k} of {n}: {e:?}"),
    }
    if k <= last_read {
        assert!(r.is_err(), "k = {k} of {n}: a lost read went unnoticed");
    }
}

#[test]
fn bring_up_and_delivery_pass_the_fence_and_sync_audits() {
    let (sim, m) = faulty(model(), ());
    up(&sim, &m).unwrap();
    // A GICv2 SGI publishes the sender's memory: write some first.
    let (sim2, m2) = faulty(
        ModelConfig {
            version: gic_model::Version::V2,
            ..ModelConfig::default()
        },
        (),
    );
    let cfg2 = gic::Config::for_gicv2(&gic::Firmware::default(), false, 0x2000);
    let dist = v2::Distributor::new(&m2, cfg2).unwrap();
    let cpu = v2::CpuInterface::new(Window::new(&m2, CPU_IF_BASE), &cfg2);
    dist.init().unwrap();
    cpu.init(&dist).unwrap();
    let mut buf = sim2.alloc(64, 64);
    buf.write_bytes(0, &[1; 64]);
    buf.sync_for_device(0, 64);
    dist.send_sgi(&sim2, 1, 3).unwrap();
    for (t, map) in [
        (sim.records(), gic::regs::gicd::GICD),
        (sim.records(), gic::regs::gicr::GICR),
        (sim2.records(), gic::regs::gicv2::GICV2_DIST),
    ] {
        assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
    }
}

/// GICv3: the frames leave after `k` accesses, for `k` over every access
/// bring-up makes: bring-up fails with `Gone` (never a timeout, "no
/// redistributor", a panic or an all-ones `GICD_TYPER` taken for 1020
/// SPIs) or, when only trailing writes were lost, returns what the intact
/// GIC returned.
#[test]
fn gone_after_every_access_of_v3_bring_up_is_gone() {
    let (sim, m) = faulty(model(), ());
    let clean = up(&sim, &m).unwrap();
    let n = m.accesses();
    // The last access is the IROUTER read-back: every k before it fails.
    for k in 0..=n {
        let (sim, m) = faulty(model(), GoneAfter { accesses: k });
        check(k, n, n - 1, &clean, &up(&sim, &m), |e| e.kind());
    }
}

/// GICv2: distributor attach and init, CPU interface init.
fn up2<M: Mmio>(m: &M) -> Result<(u32, u32, u8)> {
    let cfg = gic::Config::for_gicv2(&gic::Firmware::default(), false, 0x2000);
    let dist = v2::Distributor::new(m, cfg)?;
    let cpu = v2::CpuInterface::new(Window::new(m, CPU_IF_BASE), &cfg);
    dist.init()?;
    let mask = cpu.init(&dist)?;
    Ok((dist.typer().0, dist.gic_irqs(), mask))
}

fn model2() -> ModelConfig {
    ModelConfig {
        version: gic_model::Version::V2,
        it_lines: 1,
        ..ModelConfig::default()
    }
}

#[test]
fn gone_after_every_access_of_v2_bring_up_is_gone() {
    let (_sim, m) = faulty(model2(), ());
    let clean = up2(&m).unwrap();
    let n = m.accesses();
    // cpu.init's last read is GICC_CTLR; only its write follows.
    for k in 0..=n {
        let (_sim, m) = faulty(model2(), GoneAfter { accesses: k });
        check(k, n, n - 2, &clean, &up2(&m), |e| e.kind());
    }
}

proptest! {
    /// The same over a GIC with the most SPIs and Extended SPIs Linux
    /// handles, at sampled `k`.
    #[test]
    fn gone_at_any_access_of_a_large_v3_is_gone(permille in 0u64..1000) {
        let big = ModelConfig { it_lines: 31, ..model() };
        let (sim, m) = faulty(big, ());
        let clean = up(&sim, &m).unwrap();
        let n = m.accesses();
        let k = n * permille / 1000;
        let (sim, m) = faulty(big, GoneAfter { accesses: k });
        check(k, n, n - 1, &clean, &up(&sim, &m), |e| e.kind());
    }
}

#[test]
fn redistributor_walk_over_a_departed_region_is_gone() {
    // Finding: an all-ones GICR_PIDR2 was "no redistributor present" and
    // an all-ones GICR_TYPER ended the walk on its Last bit.
    let (_sim, m) = faulty(model(), GoneAfter { accesses: 0 });
    let region = Window::new(&m, REDIST_BASE);
    assert_eq!(
        rdist::find(&region, 2 * REDIST_STRIDE, None, false, aff(1)),
        Err(gic::Error::Gone)
    );
    let (_sim, m) = faulty(model(), GoneAfter { accesses: 1 });
    let region = Window::new(&m, REDIST_BASE);
    assert_eq!(
        rdist::find(&region, 2 * REDIST_STRIDE, None, false, aff(1)),
        Err(gic::Error::Gone)
    );
}

#[test]
fn distributor_leaving_after_pidr2_is_gone_not_1020_spis() {
    for k in 1..=3 {
        let (_sim, m) = faulty(model(), GoneAfter { accesses: k });
        assert_eq!(
            Distributor::new(&m, cfg()).err(),
            Some(gic::Error::Gone),
            "k = {k}"
        );
    }
}

#[test]
fn gicv2_departed_target_mask_is_gone_not_every_cpu() {
    // Finding: an all-ones ITARGETSR folded to CPU mask 0xff, and init
    // targeted every SPI at CPUs 0-7.
    let (_sim, m) = faulty(model2(), ());
    let cfg = gic::Config::for_gicv2(&gic::Firmware::default(), false, 0x2000);
    let dist = v2::Distributor::new(&m, cfg).unwrap();
    let (_sim, gone) = faulty(model2(), GoneAfter { accesses: 1 });
    let d = v2::Distributor::new(&gone, cfg).unwrap();
    assert_eq!(d.cpu_mask(), Err(gic::Error::Gone));
    assert_eq!(d.init(), Err(gic::Error::Gone));
    let cpu = v2::CpuInterface::new(Window::new(&gone, CPU_IF_BASE), &cfg);
    assert_eq!(cpu.init(&dist), Err(gic::Error::Gone));
}

#[test]
fn trigger_read_back_from_a_departed_frame_is_gone_not_refused() {
    // Finding: an all-ones ICFGR read-back was "write did not stick":
    // Invalid::TriggerNotAccepted for an SPI, Ok(false) ("secure or
    // misconfigured") for a PPI.
    let (sim, m) = faulty(model(), ());
    up(&sim, &m).unwrap();
    // Attach reads four registers; then the configuration read and the
    // write reach the GIC and the read-back does not.
    let f = Faulty::new(&m, GoneAfter { accesses: 4 + 2 });
    let dist = Distributor::new(&f, cfg()).unwrap();
    assert_eq!(f.accesses(), 4);
    assert_eq!(dist.set_trigger(SPI, Trigger::Level), Err(gic::Error::Gone));
    // PE 1's redistributor: one TYPER read at attach.
    let f = Faulty::new(&m, GoneAfter { accesses: 1 + 2 });
    let rd = Redistributor::new(Window::new(&f, REDIST_BASE + REDIST_STRIDE), cfg()).unwrap();
    assert_eq!(rd.set_trigger(PPI, Trigger::Edge), Err(gic::Error::Gone));
}
