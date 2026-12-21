//! Bank-level behavior including split clocks, reset, faults and IRQs.
mod common;
use common::{cfg, link, source, world};
use csi2::Phy;
use qcom_csiphy::{Config, Input};
use qcom_csiphy_model::{Fault as Injection, ModelConfig, PhyModel};
use sim::DMA_BASE;

use hw::{Bound, Instant, time::us};
use qcom_csiphy::{Controller, Error, Fault, Invalid, Irq, State, Unsupported, Wait, regs};
use sim::Sim;

#[test]
fn full_dphy_and_reordered_lane_subset() {
    for (lanes, bits) in [(&[2, 0, 1, 3][..], 0xd5), (&[3, 1], 0xc4), (&[0], 0x81)] {
        let l = link(Phy::Dphy, lanes, 1_600_000_000);
        let s = world();
        let mut c =
            Controller::new(s.mmio(), Config::new(Input::from_link(l, 19).unwrap())).unwrap();
        assert_eq!(s.records().len(), 0);
        s.run(c.start(&s)).unwrap();
        assert_eq!(s.now(), Instant::ZERO + us(7));
        assert_eq!(c.state(), State::Running);
        s.with_device(|m, _| {
            assert_eq!(m.word(regs::LANE_ENABLE), bits);
            assert!(m.accepts(l, 19));
            assert!(!m.accepts(l, 17));
            assert_eq!(m.resets(), 1);
            assert_eq!(m.violations(), 0);
        });
        s.run(c.stop(&s)).unwrap();
        s.with_device(|m, _| {
            assert!(!m.accepts(l, 19));
            assert_eq!(m.word(regs::LANE_ENABLE), 0);
            assert_eq!(m.resets(), 2);
        });
    }
}

#[test]
fn split_dphy_uses_lane_three_as_secondary_clock() {
    let first = link(Phy::Dphy, &[1, 0], 1_400_000_000);
    let second = link(Phy::Dphy, &[2], 800_000_000);
    let mut cfg = Config::new(Input::from_link(first, 16).unwrap());
    cfg.additional[0] = Some(Input::from_link(second, 21).unwrap());
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    assert_eq!(
        s.run(c.start_selected(&s, 4)),
        Err(Invalid::Active(4).into())
    );
    assert_eq!(s.records().len(), 0);
    s.run(c.start_selected(&s, 0)).unwrap();
    assert_eq!(c.state(), State::Ready);
    for i in [1, 3, 2, 0] {
        s.run(c.set_active(&s, i)).unwrap();
        assert_eq!(c.active(), i);
        s.with_device(|m, _| {
            assert_eq!(m.accepts(first, 16), i & 1 != 0);
            assert_eq!(m.accepts(second, 21), i & 2 != 0);
            assert_eq!(m.resets(), 1);
        });
    }
}

#[test]
fn cphy_bands_per_trio_and_full_settle_counter() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.now(), Instant::ZERO + us(37));
    let sources = [
        (2, 2_500_000_000, 0x137),
        (0, 3_500_000_000, 0x1234),
        (1, 4_500_000_000, 0xabcd),
    ];
    for enabled in [7, 1, 4, 3, 0] {
        s.run(c.set_active(&s, enabled)).unwrap();
        for (i, (n, rate, cnt)) in sources.iter().copied().enumerate() {
            let l = link(Phy::Cphy, &[n], rate);
            s.with_device(|m, _| {
                assert_eq!(m.violations(), 0);
                assert_eq!(m.accepts(l, cnt), enabled & (1 << i) != 0);
            });
        }
    }
}

#[test]
fn multi_trio_input_configures_only_selected_tuning_points() {
    let s = world();
    let l = link(Phy::Cphy, &[2, 1], 2_500_000_001);
    let mut c =
        Controller::new(s.mmio(), Config::new(Input::from_link(l, 0x201).unwrap())).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.now(), Instant::ZERO + us(27));
    s.with_device(|m, _| {
        assert!(m.accepts(l, 0x201));
        assert_eq!(m.word(regs::LANE_CFG17.at(1, 0x100)), 0x22);
        assert_eq!(m.word(regs::LANE_ENABLE), 0x28);
        assert_eq!(m.violations(), 0);
    });
}

#[test]
fn mixed_links_conflicts_and_width_overflow_rejected() {
    let d = source(Phy::Dphy, &[0], 1_000_000_000, 7);
    for conflicting in [&[0][..], &[1], &[3], &[0, 2]] {
        let mut cfg = Config::new(d);
        cfg.additional[0] = Some(source(Phy::Dphy, conflicting, 1_000_000_000, 7));
        assert!(matches!(
            cfg.plan(),
            Err(Error::Invalid(Invalid::Mapping(_)))
        ));
    }
    let mut mixed = cfg();
    mixed.additional[1] = Some(d);
    assert_eq!(mixed.plan(), Err(Unsupported::Mixed.into()));
    assert_eq!(
        Input::from_techpack(d.lanes, 1, 51_200_000_000),
        Err(Invalid::Settle(256).into())
    );
    assert_eq!(
        Input::from_techpack(d.lanes, 1, 51_199_999_999)
            .unwrap()
            .settle,
        255
    );
    assert!(Input::from_link(link(Phy::Cphy, &[0], 4_500_000_001), 1).is_err());
}

#[test]
fn irq_masks_latched_status_and_or_merge() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    let irq = c.irq_handle();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Signal { bank: 2, bits: 4 }));
    assert!(!s.irq_asserted());
    s.with_device(|m, _| {
        m.inject(Injection::Signal {
            bank: 10,
            bits: 0x80,
        });
    });
    assert!(s.irq_asserted());
    let snapshot = irq.take_irq();
    assert!(!s.irq_asserted());
    assert_eq!(c.on_irq(snapshot), Ok(true));
    s.with_device(|m, _| m.inject(Injection::Signal { bank: 2, bits: 1 }));
    assert_eq!(c.poll(), Ok(true));
    assert_eq!(c.poll(), Ok(false));
    let events = c.take_events();
    assert_eq!(events.status[2], 5);
    assert_eq!(events.status[10], 0x80);
    assert_eq!(c.take_events(), Irq::EMPTY);
    s.with_device(|m, _| {
        assert_eq!(m.clears(), 2);
        m.vanish();
    });
    assert_eq!(c.on_irq(irq.take_irq()), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn lane_register_timeout_recovery_and_external_change() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.inject(Injection::Ignore(regs::LANE_ENABLE)));
    assert!(matches!(
        s.run_within(us(100), c.start(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Enable(0x2a),
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Override(2)));
    assert_eq!(
        s.run(c.set_active(&s, 1)),
        Err(Fault::Lanes {
            expected: 0x2a,
            observed: 2
        }
        .into())
    );
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn delayed_lane_readback_uses_configured_deadline() {
    let s = Sim::new(
        PhyModel::new(ModelConfig {
            propagation: us(3),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut cfg = cfg();
    cfg.timeouts.enable = Bound::new(us(10), us(1));
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.now(), Instant::ZERO + us(40));
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn stop_recovers_interrupted_analogue_tuning() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert!(s.run_within(us(9), c.start(&s)).is_none());
    assert_eq!(c.state(), State::Configuring);
    assert_eq!(s.run(c.set_active(&s, 1)), Err(Invalid::State.into()));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}
