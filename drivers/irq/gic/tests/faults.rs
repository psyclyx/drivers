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
fn failed_powerdown_finishes_sleep_before_releasing_the_redistributor() {
    let model = ModelConfig::default();
    let w = world_with(model, short());
    let h = &w.sim;
    h.run(w.rd.wake(h)).unwrap();
    let started = h.now();
    assert!(
        h.run_within(Duration::from_micros(1), w.rd.sleep(h))
            .is_none()
    );
    // A second cancellation must not discard the outstanding request.
    assert!(
        h.run_within(Duration::from_micros(1), w.rd.wake(h))
            .is_none()
    );
    h.run(w.rd.wake(h)).unwrap();
    assert_eq!(h.now().since(started), model.waker_delay * 2);
    let awake = h.now();
    h.run(w.rd.wake(h)).unwrap();
    assert_eq!(h.now(), awake);
}

#[test]
fn sleep_waits_for_a_pending_wake_even_if_power_control_is_read_only() {
    for writable in [false, true] {
        let model = ModelConfig::default();
        let w = world_with(model, short());
        let h = &w.sim;
        let started = h.now();
        assert!(
            h.run_within(Duration::from_micros(1), w.rd.wake(h))
                .is_none()
        );
        if !writable {
            h.with_device(|m, _| m.inject(Fault::WakerReadOnly(0)));
        }
        assert_eq!(h.run(w.rd.sleep(h)), Ok(writable));
        let cycles = if writable { 2 } else { 1 };
        assert_eq!(h.now().since(started), model.waker_delay * cycles);
        h.run(w.rd.wake(h)).unwrap();
        if !writable {
            assert_eq!(h.run(w.rd.sleep(h)), Ok(false));
            assert_eq!(h.now().since(started), model.waker_delay);
        }
    }
}

#[test]
fn stuck_wake_cannot_be_reversed_by_sleep() {
    let w = world_with(ModelConfig::default(), short());
    let h = &w.sim;
    h.with_device(|m, _| m.inject(Fault::WakerStuck(0)));
    assert!(
        h.run_within(Duration::from_micros(1), w.rd.wake(h))
            .is_none()
    );
    h.clear_trace();
    assert!(matches!(
        h.run(w.rd.sleep(h)),
        Err(Error::Timeout {
            waiting_for: Wait::RedistWake,
            ..
        })
    ));
    assert_eq!(
        sim::trace::count_writes(
            &h.records(),
            gic_model::REDIST_BASE + gic::regs::gicr::WAKER.offset
        ),
        0
    );
}

#[test]
fn cancelled_routing_restores_the_enable_after_a_distributor_readback() {
    use gic::regs::{bank, gicd};
    use sim::trace::find_read;
    let mut w = world_with(
        ModelConfig {
            cpus: 2,
            ..ModelConfig::default()
        },
        short(),
    );
    bring_up(&mut w);
    let h = &w.sim;
    let clear = bank::ICENABLER + 4;
    let set = bank::ISENABLER + 4;
    let router = gicd::IROUTER.offset + 40 * 8;
    w.dist.set_trigger(40, gic::Trigger::Edge).unwrap();
    w.dist.enable(40).unwrap();
    w.dist.set_pending(40, true).unwrap();
    h.clear_trace();
    assert!(
        h.run_within(Duration::from_micros(1), w.dist.route(h, 40, aff(1)))
            .is_none()
    );
    let accesses = h.trace();
    assert_eq!(w.dist.routing(40), Ok(aff(0)));
    assert_eq!(w.dist.is_enabled(40), Ok(true));
    assert_eq!(count_writes(&accesses, router), 0);
    let disable = find_write(&accesses, clear, |v| v == 256).unwrap();
    let restore = find_write(&accesses, set, |v| v == 256).unwrap();
    assert!(find_read(&accesses[disable + 1..restore], set, |v| v & 256 == 0).is_some());
    assert_eq!(w.cpu.ack(), Some(40));
    w.cpu.eoi(40);
    h.clear_trace();
    h.run(w.dist.route(h, 40, aff(1))).unwrap();
    let accesses = h.trace();
    let disable = find_write(&accesses, clear, |v| v == 256).unwrap();
    let commit = find_write(&accesses, router, |v| v == aff(1)).unwrap();
    let rwp = u64::from(gic::regs::GicdCtlr::RWP.mask());
    assert!(
        find_read(&accesses[disable + 1..commit], gicd::CTLR.offset, |v| v
            & rwp
            == 0)
        .is_some()
    );
    let restore = find_write(&accesses, set, |v| v == 256).unwrap();
    assert!(find_read(&accesses[commit + 1..restore], router, |v| v == aff(1)).is_some());
    assert_eq!(w.dist.is_enabled(40), Ok(true));
}

#[test]
fn pending_prior_mask_stays_disabled_across_cancel_retry_and_timeout() {
    let w = world_with(
        ModelConfig {
            cpus: 2,
            ..ModelConfig::default()
        },
        short(),
    );
    let h = &w.sim;
    w.dist.enable(40).unwrap();
    let pending = w.dist.mask_nowait(40).unwrap();
    assert!(
        h.run_within(Duration::ZERO, w.dist.route(h, 40, aff(1)))
            .is_none()
    );
    assert_eq!(w.dist.is_enabled(40), Ok(false));
    assert_eq!(w.dist.routing(40), Ok(aff(0)));
    h.run(w.dist.wait_rwp(h, pending)).unwrap();
    h.run(w.dist.route(h, 40, aff(1))).unwrap();
    assert_eq!(w.dist.is_enabled(40), Ok(false));
    h.with_device(|m, _| m.inject(Fault::RwpStuck));
    for enabled in [false, true] {
        if enabled {
            w.dist.enable(40).unwrap();
        }
        assert!(matches!(
            h.run(w.dist.route(h, 40, aff(0))),
            Err(Error::Timeout {
                waiting_for: Wait::DistRwp,
                ..
            })
        ));
        assert_eq!(w.dist.routing(40), Ok(aff(1)));
        assert_eq!(w.dist.is_enabled(40), Ok(enabled));
    }
}

#[test]
fn routing_rejects_a_lost_mask_route_or_unmask() {
    use gic::regs::{bank, gicd};
    use probe::fault::{DropWrites, Faulty};
    let enable = bank::ISENABLER + 4;
    for offset in [bank::ICENABLER + 4, gicd::IROUTER.offset + 40 * 8, enable] {
        let w = world_with(
            ModelConfig {
                cpus: 2,
                ..ModelConfig::default()
            },
            short(),
        );
        w.dist.enable(40).unwrap();
        let regs = Faulty::new(w.sim.mmio(), DropWrites { offset });
        let dist = Distributor::new(regs, w.cfg).unwrap();
        assert_eq!(
            w.sim.run(dist.route(&w.sim, 40, aff(1))),
            Err(gic::Invalid::RouteNotAccepted { intid: 40 }.into())
        );
        assert_eq!(w.dist.is_enabled(40), Ok(offset != enable));
        assert_eq!(
            w.dist.routing(40),
            Ok(if offset == enable { aff(1) } else { aff(0) })
        );
    }
}

#[test]
fn partial_destination_is_repaired_before_the_spi_can_be_restored() {
    use hw::regmap::Width;
    use probe::fault::{Faulty, Plan};

    const ROUTER: usize = gic::regs::gicd::IROUTER.offset + 40 * 8;
    const NEW: u64 = 1 << 32 | 1;
    struct LowWord {
        refuse_repair: bool,
    }
    impl Plan for LowWord {
        fn write(&self, _: u64, offset: usize, _: Width, value: u64) -> Option<u64> {
            if offset == ROUTER {
                if value == NEW {
                    return Some(value & u64::from(u32::MAX));
                }
                if self.refuse_repair {
                    return None;
                }
            }
            Some(value)
        }
    }

    for refuse_repair in [false, true] {
        let w = world_with(ModelConfig::default(), short());
        w.dist.enable(40).unwrap();
        let regs = Faulty::new(w.sim.mmio(), LowWord { refuse_repair });
        let dist = Distributor::new(regs, w.cfg).unwrap();
        assert_eq!(
            w.sim.run(dist.route(&w.sim, 40, NEW)),
            Err(gic::Invalid::RouteNotAccepted { intid: 40 }.into())
        );
        assert_eq!(w.dist.is_enabled(40), Ok(!refuse_repair));
        assert_eq!(w.dist.routing(40), Ok(u64::from(refuse_repair)));
        assert_eq!(
            count_writes(&w.sim.trace(), gic::regs::bank::ISENABLER + 4),
            if refuse_repair { 1 } else { 2 }
        );
    }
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
