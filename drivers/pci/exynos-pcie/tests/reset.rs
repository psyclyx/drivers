//! Reset ownership and reference timing across dropped futures.
mod common;
use common::{S, bring_up, check_stop, config, dual, idle, world, world_with};
use exynos_pcie::{
    Error, Fault, Invalid, Resource, State,
    regs::{elbi as e, udbg as u},
};
use exynos_pcie_model::{ELBI, Fault as Inject, ModelConfig, UDBG, resources};
use hw::time::us;
use sim::Access;

const RESET: usize = ELBI + e::SOFT_RESET.offset;

fn pulses(s: &S) -> Vec<u64> {
    s.trace()
        .into_iter()
        .filter_map(|a| match a {
            Access::Write {
                offset: RESET,
                value,
                ..
            } => Some(value & 2),
            _ => None,
        })
        .collect()
}

fn reference(s: &S) -> u32 {
    s.with_device(|m, _| m.get(UDBG, u::CONTROL))
}

#[test]
fn interrupted_reference_and_reset_settling_block_teardown() {
    for elapsed in [2, 103, 115, 135, 145, 155] {
        let model = ModelConfig {
            calibration: us(2),
            ..ModelConfig::default()
        };
        let (s, mut host) = world_with(&config(), model);
        let mut op = resources(&s);
        assert_eq!(s.run_within(us(elapsed), host.start(&s, &mut op)), None);
        s.clear_trace();
        assert_eq!(host.history(0), Err(Error::Invalid(Invalid::State)));
        assert_eq!(s.run_within(us(2), host.stop(&s, &mut op)), None);
        assert!(s.trace().is_empty(), "elapsed={elapsed}");
        check_stop(&s, &mut host);
        assert_eq!(pulses(&s), [0, 2]);
    }
}

#[test]
fn interrupted_calibration_finishes_before_accessing_the_link() {
    for cfg in [config(), dual()] {
        let model = ModelConfig {
            calibration: us(2),
            ..ModelConfig::default()
        };
        let (s, mut host) = world_with(&cfg, model);
        let mut op = resources(&s);
        assert_eq!(s.run_within(us(123), host.start(&s, &mut op)), None);
        assert_eq!(pulses(&s), [2, 0]);
        assert!(!host.has(Resource::PerstReleased));
        assert!(host.has(Resource::PhyClocks));
        s.clear_trace();
        assert_eq!(s.run_within(us(6), host.stop(&s, &mut op)), None);
        assert_eq!(s.trace().len(), 0);
        assert_eq!(s.run_within(us(10), host.stop(&s, &mut op)), None);
        assert_eq!(pulses(&s), [2]);
        assert!(s.trace().into_iter().all(|a| matches!(
            a,
            Access::Write { offset: RESET, .. } | Access::Read { offset: RESET, .. }
        )));
        check_stop(&s, &mut host);
        assert_eq!(pulses(&s), [2, 0, 2]);
        bring_up(&s, &mut host);
        check_stop(&s, &mut host);
    }
}

#[test]
fn interrupted_shutdown_only_releases_the_original_pulse() {
    for cfg in [config(), dual()] {
        let (s, mut host) = world_with(&cfg, ModelConfig::default());
        bring_up(&s, &mut host);
        let mut op = resources(&s);
        s.clear_trace();
        assert_eq!(s.run_within(us(2), host.recover(&s, &mut op)), None);
        assert_eq!(pulses(&s), [0]);
        assert!(host.has(Resource::Clocks));
        assert!(!host.has(Resource::PerstReleased));
        s.clear_trace();
        assert_eq!(s.run_within(us(17), host.stop(&s, &mut op)), None);
        assert_eq!(s.trace().len(), 0);
        assert_eq!(s.run_within(us(1), host.stop(&s, &mut op)), None);
        assert_eq!(pulses(&s), [2]);
        check_stop(&s, &mut host);
        assert_eq!(pulses(&s), [2]);
        assert!(
            !s.trace()
                .into_iter()
                .any(|a| matches!(a,Access::Write{offset,..} if offset==e::LTSSM.offset))
        );
    }
}

#[test]
fn final_clock_gate_does_not_replay_analog_shutdown() {
    for (cfg, elapsed) in [(config(), 75), (dual(), 36)] {
        let (s, mut host) = world_with(&cfg, ModelConfig::default());
        bring_up(&s, &mut host);
        assert_eq!(
            s.run_within(us(elapsed), host.recover(&s, &mut resources(&s))),
            None
        );
        assert_eq!(reference(&s) & 3, if cfg.width == 2 { 2 } else { 0 });
        s.clear_trace();
        assert_eq!(host.history(0), Err(Error::Invalid(Invalid::State)));
        let now = s.now();
        check_stop(&s, &mut host);
        assert_eq!(s.now().since(now), us(7));
        assert_eq!(s.trace().len(), 0);
    }
}

#[test]
fn rejected_assertion_release_and_gate_keep_their_power_votes() {
    for fault in [
        Inject::PowerReset { release: false },
        Inject::PowerReset { release: true },
        Inject::ReferenceGate,
    ] {
        for cfg in [config(), dual()] {
            let (s, mut host) = world_with(&cfg, ModelConfig::default());
            bring_up(&s, &mut host);
            s.with_device(|m, _| m.inject(fault));
            assert!(matches!(
                s.run(host.stop(&s, &mut resources(&s))),
                Err(Error::Device(Fault::Readback { .. }))
            ));
            assert_eq!(host.state(), State::Failed);
            assert!(host.has(Resource::PhyClocks));
            assert!(host.has(Resource::Domain));
            assert!(!host.has(Resource::PerstReleased));
            s.with_device(|m, _| m.clear());
            s.clear_trace();
            check_stop(&s, &mut host);
            match fault {
                Inject::PowerReset{release:false} => assert_eq!(pulses(&s),[0,2]),
                Inject::PowerReset{release:true} => assert_eq!(pulses(&s),[2]),
                _ => assert!(s.trace().into_iter().all(|a|matches!(a,
                    Access::Read{offset,..}|Access::Write{offset,..} if offset==UDBG+u::CONTROL.offset))),
            }
        }
    }
}

#[test]
fn isolated_removal_during_an_asserted_reset_needs_no_mmio() {
    let (s, mut host) = world();
    bring_up(&s, &mut host);
    let mut op = resources(&s);
    assert_eq!(s.run_within(us(4), host.recover(&s, &mut op)), None);
    assert_eq!(s.with_device(|m, _| m.get(ELBI, e::SOFT_RESET)) & 2, 0);
    s.with_device(|m, _| m.vanish());
    s.clear_trace();
    s.run(host.release_removed(&s, &mut op)).unwrap();
    assert_eq!(s.trace().len(), 0);
    assert_eq!(host.state(), State::Stopped);
    idle(&s);
}
