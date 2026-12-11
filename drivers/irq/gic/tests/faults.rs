//! Fault injection: the waits are bounded and say what they waited for.

mod common;

use common::*;
use core::time::Duration;
use gic::{Config, Distributor, Error, Firmware, Priorities, Unsupported, Wait};
use gic_model::{Fault, GicModel, ModelConfig};
use sim::{DMA_BASE, Sim};

fn short() -> Config {
    Config {
        timeouts: fast(),
        ..config(ModelConfig::default())
    }
}

#[test]
fn rwp_stuck_times_out_naming_the_register() {
    let w = world_with(ModelConfig::default(), short());
    w.sim.with_device(|m, _| m.inject(Fault::RwpStuck));
    let prio = Priorities::new(true, true);
    match w.sim.run(w.dist.init(&w.sim, &prio, 0)) {
        Err(Error::Timeout {
            waiting_for: Wait::DistRwp,
            timeout,
        }) => {
            assert_eq!(timeout.after, Duration::from_micros(50));
        }
        r => panic!("{r:?}"),
    }
    assert!(matches!(
        w.sim.run(w.rd.init(&w.sim, &prio)),
        Err(Error::Timeout {
            waiting_for: Wait::RedistRwp,
            ..
        })
    ));
}

/// `mask_nowait` is the sync half: it returns at once even while RWP is
/// stuck (an IRQ context can call it), and only `wait_rwp` waits.
#[test]
fn mask_nowait_returns_while_rwp_is_stuck() {
    let w = world_with(ModelConfig::default(), short());
    w.sim.with_device(|m, _| m.inject(Fault::RwpStuck));
    let t0 = w.sim.now();
    let pending = w.dist.mask_nowait(40).unwrap();
    assert_eq!(w.sim.now(), t0, "no time passed");
    assert_eq!(w.dist.is_enabled(40), Ok(false));
    assert!(matches!(
        w.sim.run(w.dist.wait_rwp(&w.sim, pending)),
        Err(Error::Timeout {
            waiting_for: Wait::DistRwp,
            ..
        })
    ));
    let pending = w.rd.mask_nowait(27).unwrap();
    assert!(matches!(
        w.sim.run(w.rd.wait_rwp(&w.sim, pending)),
        Err(Error::Timeout {
            waiting_for: Wait::RedistRwp,
            ..
        })
    ));
}

#[test]
fn redistributor_that_never_wakes() {
    let w = world_with(ModelConfig::default(), short());
    w.sim.with_device(|m, _| m.inject(Fault::WakerStuck(0)));
    assert!(matches!(
        w.sim.run(w.rd.wake(&w.sim)),
        Err(Error::Timeout {
            waiting_for: Wait::RedistWake,
            ..
        })
    ));
    assert!(
        w.sim
            .events()
            .iter()
            .any(|e| e.contains("RedistWake") && e.contains("timed out"))
    );
    // MSM8996 firmware: the driver never touches GICR_WAKER.
    let w = world_with(
        ModelConfig::default(),
        Config {
            quirks: gic::Quirks::GICR_WAKER_MSM8996,
            ..short()
        },
    );
    w.sim.with_device(|m, _| m.inject(Fault::WakerStuck(0)));
    w.sim.clear_trace();
    assert_eq!(w.sim.run(w.rd.wake(&w.sim)), Ok(()));
    assert_eq!(w.sim.run(w.rd.sleep(&w.sim)), Ok(false));
    assert_eq!(w.sim.trace(), []);
}

#[test]
fn sre_locked_at_el2() {
    let w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(Fault::SreLocked));
    assert_eq!(w.cpu.enable_sre(), Err(Unsupported::SreDisabled.into()));
}

#[test]
fn fixed_ppi_configuration_is_a_warning_not_an_error() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    w.sim
        .with_device(|m, _| m.inject(Fault::FixedPpiConfig(23)));
    assert_eq!(w.rd.set_trigger(23, gic::Trigger::Edge), Ok(false));
}

#[test]
fn not_a_gicv3_and_gone() {
    // A GICv2 distributor at the address.
    let sim = Sim::new(GicModel::new(ModelConfig::gicv2()), DMA_BASE);
    let cfg = Config::for_iidr(0, &Firmware::default(), false);
    assert_eq!(
        Distributor::new(sim.mmio(), cfg).err(),
        Some(Unsupported::NotGicV3 { arch: 0 }.into())
    );
    let sim = Sim::new(GicModel::new(ModelConfig::default()), DMA_BASE);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(Distributor::new(sim.mmio(), cfg).err(), Some(Error::Gone));
    assert!(gic::v2::Distributor::new(sim.mmio(), cfg).is_err());
    // Gone after attach: a wait reports it at once.
    let w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(w.sim.run(w.dist.mask(&w.sim, 40)), Err(Error::Gone));
}

#[test]
fn quirks_change_attach() {
    // HIP06 claims ESPIs it does not have; Cavium cannot read TYPER2.
    let sim = Sim::new(
        GicModel::new(ModelConfig {
            nassgi_cap: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let cav = Config::for_iidr(0xa000_034c, &Firmware::default(), false);
    let d = Distributor::new(sim.mmio(), cav).unwrap();
    assert_eq!(d.typer2().0, 0);
    let plain = Config::for_iidr(0x0300_043b, &Firmware::default(), false);
    let d = Distributor::new(sim.mmio(), plain).unwrap();
    assert!(d.typer2().is_set(gic::regs::GicdTyper2::N_ASSGI_CAP));
    let prio = Priorities::new(true, true);
    sim.run(d.init(&sim, &prio, 0)).unwrap();
    assert_eq!(
        sim.with_device(|m, _| m.gicd_ctlr()) & (1 << 8),
        1 << 8,
        "nASSGIreq"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("without active state"))
    );
}
