//! Fault injection: the waits are bounded and say what they waited for.

mod common;

use common::*;
use core::time::Duration;
use pure_gic::{Config, Distributor, Error, Firmware, Priorities, Timeouts, Unsupported, Wait};
use pure_gic_model::{Fault, GicModel, ModelConfig};
use pure_hw::BusAddr;
use pure_sim::Sim;

fn short(c: Config) -> Config {
    Config {
        timeouts: Timeouts {
            rwp: Duration::from_micros(50),
            rwp_poll: Duration::from_micros(1),
            waker: Duration::from_micros(50),
            waker_poll: Duration::from_micros(1),
        },
        ..c
    }
}

#[test]
fn rwp_stuck_times_out_naming_the_register() {
    let w = world_with(ModelConfig::default(), 0, short);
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

#[test]
fn redistributor_that_never_wakes() {
    let w = world_with(ModelConfig::default(), 0, short);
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
            .logs()
            .iter()
            .any(|(_, l)| l.contains("failed to wakeup"))
    );
    // MSM8996 firmware: the driver never touches GICR_WAKER.
    let w = world_with(ModelConfig::default(), 0, |c| Config {
        quirks: pure_gic::Quirks::GICR_WAKER_MSM8996,
        ..short(c)
    });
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
    assert_eq!(w.rd.set_trigger(23, pure_gic::Trigger::Edge), Ok(false));
}

#[test]
fn not_a_gicv3_and_gone() {
    // A GICv2 distributor at the address.
    let sim = Sim::new(GicModel::new(ModelConfig::gicv2()), BusAddr(0));
    let cfg = Config::for_iidr(0, &Firmware::default(), false);
    assert_eq!(
        Distributor::new(sim.mmio(), cfg).err(),
        Some(Unsupported::NotGicV3 { arch: 0 }.into())
    );
    let sim = Sim::new(GicModel::new(ModelConfig::default()), BusAddr(0));
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        Distributor::new(sim.mmio(), cfg).err(),
        Some(Error::ControllerGone)
    );
    assert!(pure_gic::v2::Distributor::new(sim.mmio(), cfg).is_err());
    // Gone after attach: a wait reports it at once.
    let w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(
        w.sim.run(w.dist.wait_for_rwp(&w.sim)),
        Err(Error::ControllerGone)
    );
}

#[test]
fn quirks_change_attach() {
    // HIP06 claims ESPIs it does not have; Cavium cannot read TYPER2.
    let sim = Sim::new(
        GicModel::new(ModelConfig {
            nassgi_cap: true,
            ..ModelConfig::default()
        }),
        BusAddr(0),
    );
    let cav = Config::for_iidr(0xa000_034c, &Firmware::default(), false);
    let d = Distributor::new(sim.mmio(), cav).unwrap();
    assert_eq!(d.typer2().0, 0);
    let plain = Config::for_iidr(0x0300_043b, &Firmware::default(), false);
    let d = Distributor::new(sim.mmio(), plain).unwrap();
    assert!(d.typer2().is_set(pure_gic::regs::GicdTyper2::N_ASSGI_CAP));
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
