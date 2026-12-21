//! Protection lifetime, split sources, rejected calls and recovery.
mod common;
use common::{cfg, source, world};
use csi2::Phy;
use hw::{Kind, time::us};
use qcom_csiphy::{
    Config, Error, Fault, Invalid, State, regs,
    secure::{Phase, Protected},
};
use qcom_csiphy_model::{Fault as Injection, PhyModel, secure::Monitor};
use scm::{Mode, service::camera_phy};
use scm_model::endpoint::{Endpoint, Failure};
use sim::Sim;

fn firmware(s: &Sim<PhyModel>) -> Endpoint<'_, PhyModel, Monitor> {
    Endpoint::new(s).with_mode(Mode::Standard)
}

#[test]
fn cphy_independent_trios_reuse_only_existing_grants() {
    let s = world();
    let mut fw = firmware(&s);
    let mut p = Protected::new(s.mmio(), cfg(), 5, 0b101).unwrap();
    assert_eq!(p.phase(), Phase::Idle);
    s.run(p.activate(&s, &mut fw, 0b011)).unwrap();
    assert_eq!(p.device().active(), 3);
    assert_eq!(p.phase(), Phase::Live);
    assert_eq!(p.held(), 1);
    assert_eq!(fw.firmware.held(), 4u64 << 40);
    assert_eq!(s.with_device(|m, _| m.word(regs::LANE_ENABLE)), 0x22);
    s.run(p.activate(&s, &mut fw, 0b111)).unwrap();
    s.run(p.activate(&s, &mut fw, 0b111)).unwrap();
    assert_eq!(p.held(), 5);
    assert_eq!(fw.firmware.held(), 6u64 << 40);
    s.with_device(|m, _| {
        m.inject(Injection::Signal {
            bank: 2,
            bits: 0x41,
        });
    });
    assert!(p.on_irq(p.device().irq_handle().take_irq()).unwrap());
    assert_eq!(p.take_events().status[2], 0x41);
    assert!(!p.poll().unwrap());
    s.run(p.activate(&s, &mut fw, 0b110)).unwrap();
    assert_eq!(p.held(), 4);
    assert_eq!(fw.firmware.held(), 2u64 << 40);
    s.run(p.activate(&s, &mut fw, 0)).unwrap();
    assert_eq!(p.device().state(), State::Ready);
    assert_eq!(p.held(), 0);
    assert_eq!(fw.firmware.held(), 0);
    assert_eq!(
        fw.calls,
        [
            camera_phy(true, 4u64 << 40),
            camera_phy(true, 2u64 << 40),
            camera_phy(false, 4u64 << 40),
            camera_phy(false, 2u64 << 40)
        ]
    );
    let mut p = p.into_inner().err().unwrap();
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(p.phase(), Phase::Idle);
    assert_eq!(s.with_device(|m, _| m.violations()), 0);
    assert!(p.into_inner().is_ok());
}

#[test]
fn split_pairs_use_data_lanes_and_exclude_both_clocks() {
    let s = world();
    let mut fw = firmware(&s);
    let mut config = Config::new(source(Phy::Dphy, &[1, 0], 1_100_000_000, 19));
    config.additional[1] = Some(source(Phy::Dphy, &[2], 1_300_000_000, 21));
    let mut p = Protected::new(s.mmio(), config, 2, 5).unwrap();
    s.run(p.activate(&s, &mut fw, 1)).unwrap();
    assert_eq!(fw.firmware.held(), 0x18_0000);
    s.run(p.activate(&s, &mut fw, 4)).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(regs::LANE_ENABLE)), 0x50);
    assert_eq!(fw.firmware.held(), 0x20_0000);
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(
        fw.calls,
        [
            camera_phy(true, 0x18_0000),
            camera_phy(true, 0x20_0000),
            camera_phy(false, 0x18_0000),
            camera_phy(false, 0x20_0000)
        ]
    );
    assert_eq!(fw.firmware.held(), 0);
    assert_eq!(s.with_device(|m, _| m.violations()), 0);
}

#[test]
fn malformed_masks_and_slots_are_rejected_without_effects() {
    let s = world();
    for (index, secure, error) in [
        (6, 1, Invalid::Index(6)),
        (0, 0, Invalid::Active(0)),
        (1, 8, Invalid::Active(8)),
    ] {
        assert_eq!(
            Protected::new(s.mmio(), cfg(), index, secure).err(),
            Some(error.into())
        );
    }
    let mut fw = firmware(&s);
    let mut p = Protected::new(s.mmio(), cfg(), 0, 7).unwrap();
    assert_eq!(
        s.run(p.activate(&s, &mut fw, 8)),
        Err(Invalid::Active(8).into())
    );
    assert_eq!(p.phase(), Phase::Idle);
    assert_eq!(s.records().len(), 0);
    assert_eq!(fw.calls.len(), 0);
    for mask in [0, 0x80, 0x0c, 0x0101, 1 << 48] {
        assert_eq!(fw.firmware.apply(&camera_phy(true, mask)), None);
    }
    assert_eq!(fw.firmware.held(), 0);
}

#[test]
fn rejected_or_lost_acquisitions_never_enable_the_receiver() {
    for (failure, obligation, committed) in [
        (Failure::Busy, 0, 0),
        (Failure::Before(Kind::Device), 1, 0),
        (Failure::Lost(Kind::Device), 1, 4),
        (Failure::Lost(Kind::Gone), 1, 4),
    ] {
        let s = world();
        let mut fw = firmware(&s);
        let mut p = Protected::new(s.mmio(), cfg(), 0, 7).unwrap();
        fw.failures.push_back(failure);
        let expected = if failure == Failure::Lost(Kind::Gone) {
            Error::Gone
        } else {
            Fault::Monitor(Kind::Device).into()
        };
        assert_eq!(s.run(p.activate(&s, &mut fw, 7)), Err(expected));
        assert_eq!(s.records().len(), 0);
        assert_eq!(fw.firmware.held(), committed);
        assert_eq!(p.held(), obligation);
        assert_eq!(p.phase(), Phase::Changing);
        assert_eq!(
            s.run(p.activate(&s, &mut fw, 7)),
            Err(Invalid::State.into())
        );
        let mut p = p.into_inner().err().unwrap();
        s.run(p.stop(&s, &mut fw)).unwrap();
        assert_eq!(s.records().len(), 0);
        assert_eq!(fw.calls.len(), 1 + obligation as usize);
        assert_eq!(fw.firmware.held(), 0);
        assert!(p.into_inner().is_ok());
    }
}

#[test]
fn cancellation_before_monitor_reply_and_during_tuning() {
    let s = world();
    let mut fw = firmware(&s);
    let mut p = Protected::new(s.mmio(), cfg(), 0, 7).unwrap();
    fw.delay = us(50);
    assert!(s.run_within(us(8), p.activate(&s, &mut fw, 7)).is_none());
    assert_eq!(p.held(), 1);
    assert_eq!(fw.firmware.held(), 0);
    let io = probe::metrics::Counters::<16>::of(&s.records());
    assert_eq!((io.mmio_reads, io.mmio_writes), (0, 0));
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.calls, [camera_phy(true, 4), camera_phy(false, 4)]);
    assert!(s.run_within(us(9), p.activate(&s, &mut fw, 7)).is_none());
    assert_eq!(p.held(), 7);
    assert_eq!(fw.firmware.held(), 7);
    assert_eq!(p.device().state(), State::Configuring);
    assert_eq!(s.with_device(|m, _| m.word(regs::LANE_ENABLE)), 0x2a);
    fw.delay = us(50);
    assert!(s.run_within(us(10), p.stop(&s, &mut fw)).is_none());
    assert_eq!(p.device().state(), State::Stopped);
    assert_eq!(s.with_device(|m, _| m.word(regs::LANE_ENABLE)), 0);
    assert_eq!(p.held(), 7);
    assert_eq!(fw.firmware.held(), 7);
    let mark = s.records().len();
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(s.records().len(), mark);
    assert_eq!(p.held(), 0);
    assert_eq!(fw.firmware.held(), 0);
}

#[test]
fn partial_change_preserves_grants_and_release_retries_after_quiescence() {
    let s = world();
    let mut fw = firmware(&s);
    let mut p = Protected::new(s.mmio(), cfg(), 0, 7).unwrap();
    s.run(p.activate(&s, &mut fw, 3)).unwrap();
    fw.failures.push_back(Failure::Lost(Kind::Device));
    assert!(s.run(p.activate(&s, &mut fw, 4)).is_err());
    assert_eq!(p.device().active(), 3);
    assert_eq!(p.held(), 7);
    assert_eq!(fw.firmware.held(), 7);
    fw.failures.push_back(Failure::Lost(Kind::Device));
    assert!(s.run(p.stop(&s, &mut fw)).is_err());
    assert_eq!(p.device().state(), State::Stopped);
    assert_eq!(fw.firmware.held(), 3);
    assert_eq!(p.held(), 7);
    let previous = s.records().len();
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(previous, s.records().len());
    assert_eq!(fw.firmware.held(), 0);
    assert_eq!(p.held(), 0);
    s.run(p.activate(&s, &mut fw, 4)).unwrap();
    fw.failures.push_back(Failure::Busy);
    assert!(s.run(p.activate(&s, &mut fw, 0)).is_err());
    assert_eq!(p.device().active(), 0);
    assert_eq!(p.held(), 4);
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.firmware.held(), 0);
}

#[test]
fn failed_disable_and_vanished_mmio_both_preserve_grants() {
    let s = world();
    let mut fw = firmware(&s);
    let mut p = Protected::new(s.mmio(), cfg(), 0, 7).unwrap();
    s.run(p.activate(&s, &mut fw, 2)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Ignore(regs::LANE_ENABLE)));
    assert!(s.run(p.stop(&s, &mut fw)).is_err());
    assert_eq!(p.held(), 2);
    assert_eq!(fw.firmware.held(), 1);
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(p.stop(&s, &mut fw)), Err(Error::Gone));
    assert_eq!(p.device().state(), State::Gone);
    assert_eq!(fw.calls.len(), 1);
    let mark = s.records().len();
    fw.failures.push_back(Failure::Busy);
    assert!(s.run(p.after_isolation(&s, &mut fw)).is_err());
    assert_eq!(p.phase(), Phase::Isolated);
    let mut p = p.into_inner().err().unwrap();
    s.run(p.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.firmware.held(), 0);
    assert_eq!(s.run(p.activate(&s, &mut fw, 2)), Err(Error::Gone));
    assert_eq!(s.records().len(), mark);
    assert!(p.into_inner().is_ok());
}

#[test]
fn through_smccc() {
    use qcom_scm_model::{
        Injection,
        fixture::{exercise, kind, sweep},
    };
    let count = sweep(&async |host, plan| {
        let mut service = Monitor::default();
        host.with_device(|m, _| m.respond_with(move |_, r| service.apply(r)));
        exercise(host, plan, async |fw| {
            let s = world();
            let config = Config::new(source(Phy::Dphy, &[3, 1, 2, 0], 1_000_000_000, 15));
            let mut p = Protected::new(s.mmio(), config, 4, 1).unwrap();
            host.with_device(|m, _| m.inject(Injection::Interrupt(0x1234)));
            s.run(p.activate(&s, fw, 1)).map_err(kind)?;
            assert_eq!(s.with_device(|m, _| m.word(regs::LANE_ENABLE)), 0xd5);
            assert_eq!(p.held(), 1);
            host.with_device(|m, _| m.inject(Injection::Response([7, 1, 2])));
            s.run(p.stop(&s, fw)).map_err(kind)?;
            // The SCM status lives in a0. a1 and later words are not status.
            let commands = host.with_device(|m, _| {
                m.requests
                    .iter()
                    .filter_map(qcom_scm_model::Invocation::request)
                    .filter(|r| r.command == scm::service::CAMERA_PHY)
                    .collect::<Vec<_>>()
            });
            assert_eq!(
                commands,
                [
                    camera_phy(true, 0x78u64 << 32),
                    camera_phy(false, 0x78u64 << 32)
                ]
            );
            assert_eq!(p.held(), 0);
            assert_eq!(s.with_device(|m, _| m.violations()), 0);
            Ok(())
        })
        .await
    });
    eprintln!("secure PHY monitor sweep over {count} accesses");
}

#[test]
fn bounded_send_futures() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measure(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let mut p = Protected::new(ZeroMmio, cfg(), 3, 7).unwrap();
    let mut fw = scm_model::Model::default();
    let h = NopHal::new();
    let sizes = [
        measure(p.activate(&h, &mut fw, 7)),
        measure(p.stop(&h, &mut fw)),
        measure(p.after_isolation(&h, &mut fw)),
    ];
    eprintln!("secure PHY future sizes {sizes:?}");
    assert!(sizes.iter().all(|n| *n < 4096));
}
