//! Independent MSI ownership, edge rearming, power and fault recovery.
mod common;
use common::{MSI, bring_up, check_stop, config, dual, world, world_with};
use exynos_pcie::{
    Config, Error, Invalid, Msi, State, Suspend,
    regs::{dbi, elbi},
};
use exynos_pcie_model::{DBI, ELBI, ModelConfig, resources};
use hw::{BusAddr, MsiMsg};
use sim::Device;

#[test]
fn legacy_assertions_are_acknowledged_without_clearing_other_sources() {
    let (s, mut h) = world_with(
        &Config {
            msi: None,
            ..config()
        },
        ModelConfig::default(),
    );
    let irq = h.irq_handle();
    bring_up(&s, &mut h);
    assert_eq!(h.allocate_msi(0, 1), Err(Error::Invalid(Invalid::Msi)));
    s.with_device(|m, _| m.intx(0b1010));
    assert!(s.irq_asserted());
    let p = irq.take_irq().unwrap();
    assert_eq!(p.intx, 0b1010);
    assert!(!p.fault());
    assert!(!s.irq_asserted());
    assert_eq!(irq.take_bank(0), Err(Error::Invalid(Invalid::Msi)));
    check_stop(&s, &mut h);
}
#[test]
fn fragmented_aligned_allocations_and_reuse() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    for (bank, n) in [(5, 1), (255, 1), (1, 3), (0, 0), (0, 64)] {
        assert_eq!(h.allocate_msi(bank, n), Err(Error::Invalid(Invalid::Msi)));
    }
    let reserved = h.reserve_msi(3, 1).unwrap();
    assert_eq!(h.reserve_msi(2, 4), Err(Error::Invalid(Invalid::Msi)));
    assert_eq!(h.reserve_msi(0, 4), Err(Error::Invalid(Invalid::Full)));
    let second = h.allocate_msi(0, 4).unwrap();
    assert_eq!((second.first(), second.count()), (4, 4));
    assert_eq!(second.message(3).unwrap().data, 7);
    assert_eq!(second.message(4), None);
    h.release_msi(reserved).unwrap();
    let first = h.allocate_msi(0, 4).unwrap();
    assert_eq!(first.first(), 0);
    assert_eq!(h.allocate_msi(0, 32), Err(Error::Invalid(Invalid::Full)));
    h.release_msi(first).unwrap();
    h.release_msi(second).unwrap();
    let full = h.allocate_msi(0, 32).unwrap();
    check_stop(&s, &mut h);
    bring_up(&s, &mut h);
    let current = h.allocate_msi(0, 32).unwrap();
    assert_eq!(h.mask_msi(&full, 0), Err(Error::Invalid(Invalid::Msi)));
    h.release_msi(current).unwrap();
    check_stop(&s, &mut h);
}
#[test]
fn merged_edge_rearms_and_preserves_masked_messages() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    let irq = h.irq_handle();
    let a = h.allocate_msi(0, 8).unwrap();
    let b = h.allocate_msi(2, 32).unwrap();
    h.mask_msi(&a, 2).unwrap();
    h.mask_msi(&b, 0).unwrap();
    s.with_device(|m, _| {
        assert!(!m.message(MsiMsg {
            address: 0,
            data: 0
        }));
        assert!(m.message(a.message(1).unwrap()));
    });
    assert!(!s.irq_asserted());
    s.with_device(|m, _| {
        assert!(m.message(a.message(3).unwrap()));
        assert!(m.message(b.message(31).unwrap()));
    });
    assert!(s.irq_asserted());
    let pending = irq.take_irq().unwrap().msi;
    assert_eq!(pending.vectors().collect::<Vec<_>>(), [3, 95]);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| {
        assert_eq!(m.get(DBI, dbi::MSI_MASK), 0xffff_ff02);
        assert_eq!(m.get(DBI, dbi::MSI_STATUS), 2);
    });
    h.mask_msi(&a, 0).unwrap();
    assert!(s.irq_asserted());
    assert_eq!(irq.take_irq().unwrap().msi.banks[0], 2);
    h.release_msi(a).unwrap();
    h.release_msi(b).unwrap();
    check_stop(&s, &mut h);
}
#[test]
fn full_width_status_and_high_messages() {
    let cfg = Config {
        msi: Some(Msi {
            address: BusAddr(0x1_2000_0000),
            address64: true,
            banks: 8,
            ..MSI
        }),
        ..config()
    };
    let (s, mut h) = world_with(&cfg, ModelConfig::default());
    bring_up(&s, &mut h);
    let irq = h.irq_handle();
    let full = h.allocate_msi(7, 32).unwrap();
    h.mask_msi(&full, 0).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(DBI, dbi::MSI_HIGH), 1);
        for i in 0..32 {
            assert!(m.message(full.message(i).unwrap()));
        }
    });
    let events = irq.take_irq().unwrap();
    assert_eq!(events.msi.banks[7], u32::MAX);
    assert!(events.msi.contains(255));
    assert!(!s.irq_asserted());
    check_stop(&s, &mut h);
}
#[test]
fn split_wires_stay_independent_and_combined_wakes() {
    let (s, mut h) = world_with(&dual(), ModelConfig::default());
    bring_up(&s, &mut h);
    let irq = h.irq_handle();
    let a = h.reserve_msi(32, 1).unwrap();
    let b = h.reserve_msi(128, 1).unwrap();
    h.mask_msi(&a, 0).unwrap();
    h.mask_msi(&b, 0).unwrap();
    s.with_device(|m, _| {
        assert!(m.message(a.message(0).unwrap()));
        assert!(m.message(b.message(0).unwrap()));
        assert_eq!(m.asserted_vectors(), [2, 5]);
    });
    assert_eq!(
        s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain)),
        Err(Error::Invalid(Invalid::Pending))
    );
    assert_eq!(h.state(), State::Running);
    assert!(irq.take_bank(1).unwrap().contains(32));
    s.with_device(|m, _| assert_eq!(m.asserted_vectors(), [5]));
    assert!(irq.take_bank(4).unwrap().contains(128));
    assert_eq!(irq.take_bank(5), Err(Error::Invalid(Invalid::Msi)));
    assert!(!s.irq_asserted());
    s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain))
        .unwrap();
    s.with_device(|m, _| {
        assert!(!m.irq_asserted());
        assert!(m.message(a.message(0).unwrap()));
        assert_eq!(m.asserted_vectors(), [0, 2]);
    });
    let events = irq.take_irq().unwrap();
    assert!(events.wake);
    assert_eq!(events.msi.banks[1], 0);
    h.on_irq(&s, events).unwrap();
    s.run(h.resume(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(ELBI, elbi::IRQ2_EN) & (1 << 17), 0);
        assert_eq!(m.asserted_vectors(), [2]);
    });
    assert!(irq.take_bank(1).unwrap().contains(32));
    check_stop(&s, &mut h);
}
#[test]
fn concurrent_ports_have_no_shared_interrupt_state() {
    let (left, mut a) = world();
    let (right, mut b) = world_with(&dual(), ModelConfig::default());
    bring_up(&left, &mut a);
    bring_up(&right, &mut b);
    let one = a.allocate_msi(0, 1).unwrap();
    let two = b.allocate_msi(0, 1).unwrap();
    a.mask_msi(&one, 0).unwrap();
    b.mask_msi(&two, 0).unwrap();
    left.with_device(|m, _| assert!(m.message(one.message(0).unwrap())));
    assert!(left.irq_asserted());
    assert!(!right.irq_asserted());
    check_stop(&left, &mut a);
    right.with_device(|m, _| assert!(m.message(two.message(0).unwrap())));
    assert!(b.irq_handle().take_bank(0).unwrap().contains(0));
    check_stop(&right, &mut b);
}
#[test]
fn link_loss_and_timeout_gate_access_then_retrain_and_replay_masks() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    let irq = h.irq_handle();
    let lease = h.allocate_msi(1, 8).unwrap();
    h.mask_msi(&lease, 0x55).unwrap();
    s.with_device(|m, _| {
        m.link_down();
        m.timeout();
    });
    let events = irq.take_irq().unwrap();
    assert!(events.link_down && events.timeout);
    h.on_irq(&s, events).unwrap();
    assert_eq!(h.state(), State::Failed);
    assert!(matches!(h.bus(), Err(Error::Invalid(Invalid::State))));
    s.run(h.recover(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(DBI, dbi::MSI_MASK.at(1, 12)), 0xffff_ff55);
        assert!(m.message(lease.message(7).unwrap()));
    });
    assert!(irq.take_irq().unwrap().msi.contains(39));
    h.release_msi(lease).unwrap();
    check_stop(&s, &mut h);
}

#[test]
fn dropped_mask_enable_and_release_are_retryable() {
    use exynos_pcie_model::Fault as Inject;
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    s.with_device(|m, _| m.inject(Inject::Msi(dbi::MSI_ENABLE.offset)));
    assert!(matches!(
        h.reserve_msi(0, 4),
        Err(Error::Device(exynos_pcie::Fault::Readback {
            wanted: 15,
            got: 0,
            ..
        }))
    ));
    s.with_device(|m, _| m.clear());
    let mut range = h.reserve_msi(0, 4).unwrap();
    let other = h.allocate_msi(0, 2).unwrap();
    h.mask_msi(&other, 0).unwrap();
    s.with_device(|m, _| m.inject(Inject::Msi(dbi::MSI_MASK.offset)));
    let error = h.mask_msi(&range, 0).unwrap_err();
    assert!(matches!(
        error,
        Error::Device(exynos_pcie::Fault::Readback { .. })
    ));
    s.with_device(|m, _| m.clear());
    h.mask_msi(&range, 0).unwrap();
    for reg in [dbi::MSI_MASK, dbi::MSI_ENABLE] {
        s.with_device(|m, _| m.inject(Inject::Msi(reg.offset)));
        let (error, returned) = h.try_release_msi(range).unwrap_err();
        assert!(matches!(
            error,
            Error::Device(exynos_pcie::Fault::Readback { .. })
        ));
        assert_eq!(h.reserve_msi(0, 4), Err(Invalid::Full.into()));
        s.with_device(|m, _| {
            m.clear();
            assert!(m.message(other.message(1).unwrap()));
        });
        assert!(
            h.irq_handle()
                .take_irq()
                .unwrap()
                .msi
                .contains(other.first() + 1)
        );
        h.try_release_msi(returned).unwrap();
        range = h.reserve_msi(0, 4).unwrap();
        h.mask_msi(&range, 0).unwrap();
    }
    h.release_msi(range).unwrap();
    h.release_msi(other).unwrap();
    check_stop(&s, &mut h);
}

#[test]
fn unconfirmed_msi_destination_fails_initialization() {
    let (s, mut h) = world();
    s.with_device(|m, _| m.inject(exynos_pcie_model::Fault::Msi(dbi::MSI_LOW.offset)));
    assert!(matches!(
        s.run(h.start(&s, &mut resources(&s))),
        Err(Error::Device(exynos_pcie::Fault::Readback { .. }))
    ));
    s.with_device(|m, _| m.clear());
    check_stop(&s, &mut h);
}

#[test]
fn deferred_routes_keep_siblings_and_exclude_a_reused_number() {
    for cfg in [config(), dual()] {
        let (s, mut h) = world_with(&cfg, ModelConfig::default());
        bring_up(&s, &mut h);
        let before = h.irq_handle();
        let old = h.reserve_msi(36, 4).unwrap();
        let other = h.reserve_msi(40, 4).unwrap();
        h.mask_msi(&old, 0).unwrap();
        h.mask_msi(&other, 0).unwrap();
        let raise = |lease: &exynos_pcie::MsiRange| {
            s.with_device(|m, _| assert!(m.message(lease.message(1).unwrap())));
        };
        let capture = |handle: &exynos_pcie::IrqHandle<_>| {
            if cfg.msi.unwrap().separate {
                handle.capture_bank(1).unwrap()
            } else {
                handle.capture().unwrap()
            }
        };
        raise(&old);
        let early = capture(&before);
        assert_eq!(
            h.on_capture(&s, early, &[&old]).unwrap().unwrap().msi.banks[1],
            0
        );

        let ready = h.irq_handle();
        raise(&old);
        raise(&other);
        let both = capture(&ready);
        h.release_msi(old).unwrap();
        let next = h.reserve_msi(36, 4).unwrap();
        h.mask_msi(&next, 0).unwrap();
        let calls = s.records().len();
        let filtered = h.on_capture(&s, both, &[&next, &other]).unwrap().unwrap();
        assert_eq!(s.records().len(), calls);
        assert_eq!(filtered.msi.vectors().collect::<Vec<_>>(), [41]);

        raise(&next);
        let current = capture(&h.irq_handle());
        assert!(
            h.on_capture(&s, current, &[&next])
                .unwrap()
                .unwrap()
                .msi
                .contains(37)
        );
        h.release_msi(next).unwrap();
        h.release_msi(other).unwrap();
        check_stop(&s, &mut h);
    }
}

#[test]
fn stale_link_faults_and_msi_cannot_cross_recovery_or_power_loss() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    let range = h.reserve_msi(20, 4).unwrap();
    h.mask_msi(&range, 0).unwrap();
    let irq = h.irq_handle();
    s.with_device(|m, _| {
        assert!(m.message(range.message(0).unwrap()));
        m.timeout();
    });
    let first = irq.capture().unwrap();
    s.with_device(|m, _| m.timeout());
    let queued = irq.capture().unwrap();
    let failed = h.on_capture(&s, first, &[&range]).unwrap().unwrap();
    assert!(failed.timeout);
    assert_eq!(failed.msi.vectors().next(), None);
    assert_eq!(h.state(), State::Failed);
    s.run(h.recover(&s, &mut resources(&s))).unwrap();
    assert_eq!(h.on_capture(&s, queued, &[&range]), Ok(None));
    assert_eq!(h.state(), State::Running);
    for mode in [Suspend::Retain, Suspend::PowerOff] {
        s.with_device(|m, _| assert!(m.message(range.message(3).unwrap())));
        let queued = h.irq_handle().capture().unwrap();
        s.run(h.suspend(&s, &mut resources(&s), mode)).unwrap();
        s.run(h.resume(&s, &mut resources(&s))).unwrap();
        let events = h.on_capture(&s, queued, &[&range]).unwrap();
        if mode == Suspend::Retain {
            assert!(events.unwrap().msi.contains(23));
        } else {
            assert!(events.is_none());
        }
    }
    let pending = h.irq_handle().capture().unwrap();
    check_stop(&s, &mut h);
    assert_eq!(h.on_capture(&s, pending, &[]), Ok(None));
}

#[test]
fn matching_msi_targets_on_distinct_ports_do_not_share_leases() {
    let (s, mut a) = world();
    let (t, mut b) = world_with(&dual(), ModelConfig::default());
    bring_up(&s, &mut a);
    bring_up(&t, &mut b);
    let one = a.reserve_msi(0, 1).unwrap();
    let two = b.reserve_msi(0, 1).unwrap();
    assert_eq!(one.message(0), two.message(0));
    let captured = a.irq_handle().capture().unwrap();
    let before = t.records().len();
    assert_eq!(b.mask_msi(&one, 0), Err(Invalid::Msi.into()));
    assert_eq!(
        b.on_capture(&t, captured, &[&two]),
        Err(Invalid::Msi.into())
    );
    assert_eq!(t.records().len(), before);
    check_stop(&s, &mut a);
    check_stop(&t, &mut b);
}

#[test]
fn pending_combined_and_legacy_lines_block_retained_sleep() {
    for msi in [None, Some(MSI)] {
        let (s, mut h) = world_with(&Config { msi, ..config() }, ModelConfig::default());
        bring_up(&s, &mut h);
        if msi.is_some() {
            let range = h.reserve_msi(0, 1).unwrap();
            h.mask_msi(&range, 0).unwrap();
            s.with_device(|m, _| assert!(m.message(range.message(0).unwrap())));
        } else {
            s.with_device(|m, _| m.intx(1));
        }
        let irq = h.irq_handle();
        assert_eq!(
            s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain)),
            Err(Invalid::Pending.into())
        );
        assert_eq!(h.state(), State::Running);
        assert!(s.irq_asserted());
        let pending = irq.take_irq().unwrap();
        assert_eq!(pending.msi.contains(0), msi.is_some());
        assert_eq!(pending.intx != 0, msi.is_none());
        s.with_device(|m, _| m.timeout());
        assert_eq!(
            s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain)),
            Err(Invalid::Pending.into())
        );
        let fault = irq.capture().unwrap();
        assert!(h.on_capture(&s, fault, &[]).unwrap().unwrap().timeout);
        check_stop(&s, &mut h);
    }
}

#[test]
fn enable_disable_and_wake_are_verified() {
    use exynos_pcie_model::Fault as Inject;
    for reg in [elbi::IRQ0_EN, elbi::IRQ1_EN, elbi::IRQ2_EN] {
        let (s, mut h) = world_with(
            &Config {
                msi: None,
                ..config()
            },
            ModelConfig::default(),
        );
        s.with_device(|m, _| m.inject(Inject::Interrupt(reg.offset)));
        assert!(
            matches!(s.run(h.start(&s,&mut resources(&s))),Err(Error::Device(exynos_pcie::Fault::Readback{offset,..})) if offset==reg.offset)
        );
        s.with_device(|m, _| m.clear());
        check_stop(&s, &mut h);
        bring_up(&s, &mut h);
        s.with_device(|m, _| m.inject(Inject::Interrupt(reg.offset)));
        assert!(
            matches!(s.run(h.stop(&s,&mut resources(&s))),Err(Error::Device(exynos_pcie::Fault::Readback{offset,..})) if offset==reg.offset)
        );
        s.with_device(|m, _| m.clear());
        check_stop(&s, &mut h);
    }
    for arm in [true, false] {
        let (s, mut h) = world_with(&dual(), ModelConfig::default());
        bring_up(&s, &mut h);
        if !arm {
            s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain))
                .unwrap();
        }
        s.with_device(|m, _| m.inject(Inject::Interrupt(elbi::IRQ2_EN.offset)));
        let result = if arm {
            s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain))
        } else {
            s.run(h.resume(&s, &mut resources(&s)))
        };
        assert!(matches!(
            result,
            Err(Error::Device(exynos_pcie::Fault::Readback { .. }))
        ));
        assert_eq!(h.state(), State::Failed);
        s.with_device(|m, _| m.clear());
        check_stop(&s, &mut h);
    }
}

#[test]
fn unconfirmed_bank_disable_requires_quiescent_retry() {
    for reg in [dbi::MSI_MASK, dbi::MSI_ENABLE] {
        let (s, mut h) = world();
        bring_up(&s, &mut h);
        let lease = h.reserve_msi(1, 1).unwrap();
        h.mask_msi(&lease, 0).unwrap();
        s.with_device(|m, _| m.inject(exynos_pcie_model::Fault::Msi(reg.offset)));
        assert!(
            matches!(s.run(h.stop(&s,&mut resources(&s))),Err(Error::Device(exynos_pcie::Fault::Readback{offset,..})) if offset==reg.offset)
        );
        assert_eq!(h.state(), State::Failed);
        s.with_device(|m, _| m.clear());
        check_stop(&s, &mut h);
    }
}
