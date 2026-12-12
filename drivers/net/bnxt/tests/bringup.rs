//! Bring-up against the model: the HWRM sequence Linux sends, what the
//! driver learns from it, every generation's ring topology, the channel's
//! modes (window and short commands) and its failures.

mod common;

use bnxt::ctrl::{FwCap, State};
use bnxt::quirks::Gen;
use bnxt::wire::HwrmErr;
use bnxt::wire::db::DbFormat;
use bnxt::wire::hwrm::req_type as rt;
use bnxt::{Error, Fault, Wait};
use bnxt_model::{BnxtModel, Fault as MFault, ModelConfig};
use common::*;
use hw::Kind;
use sim::trace;

#[test]
fn enable_sends_linux_sequence_and_learns_the_function() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Ready);
    let cmds = sim.with_device(|m: &mut BnxtModel, _| m.commands().to_vec());
    assert_eq!(
        cmds,
        [
            rt::VER_GET,
            rt::FUNC_RESET,
            rt::FUNC_QCAPS,
            rt::QUEUE_QPORTCFG,
            rt::FUNC_BACKING_STORE_QCAPS,
            rt::FUNC_BACKING_STORE_CFG,
            rt::FUNC_RESOURCE_QCAPS,
            rt::ERROR_RECOVERY_QCFG,
            rt::FUNC_DRV_RGTR,
            rt::FUNC_QCFG,
        ]
    );
    let d = ctrl.detected();
    assert_eq!(d.ver.chip_num, 0x1750);
    assert_eq!(d.generation, Gen::P5);
    assert_eq!(d.db_format(), DbFormat::P5);
    assert_eq!(d.db_offset, 0x10000);
    assert_eq!(d.ver.fw, (224, 1, 102, 0));
    assert_eq!(d.mac().octets(), [0x00, 0x0a, 0xf7, 0x12, 0x34, 0x56]);
    assert!(
        d.fw_cap
            .contains(FwCap::ERROR_RECOVERY | FwCap::NEW_RM | FwCap::STATUS_RELIABLE)
    );
    assert!(d.recovery.is_some());
    assert_eq!(d.cmd_bound.limit, hw::time::ms(500));
    assert!(sim.with_device(|m, _| m.registered()));
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
    // Every request went through the window then the trigger.
    let t = sim.trace();
    assert_eq!(trace::count_writes(&t, 0x100), 10);
    assert!(sim.with_device(|m, _| m.backing_store_configured()));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("firmware 224.1.102.0"))
    );
}

#[test]
fn every_generation_moves_a_frame_out_and_back() {
    for (chip_num, generation, format) in [
        (P3, Gen::P3, DbFormat::Legacy { double: true }),
        (P4, Gen::P4, DbFormat::Legacy { double: false }),
        (P5, Gen::P5, DbFormat::P5),
        (P7, Gen::P7, DbFormat::P7),
    ] {
        let (sim, mut ctrl) = world(ModelConfig {
            loopback: true,
            ..chip(chip_num)
        });
        bring_up(&sim, &mut ctrl);
        assert_eq!(ctrl.detected().generation, generation);
        let mut eth = open_eth(&sim, &mut ctrl, false);
        assert_eq!(ctrl.state(), State::Running);
        assert_eq!(eth.tx.ids().unwrap().tx_db.format, format);
        assert_eq!(
            eth.rx.ids().unwrap().group.is_some(),
            !generation.is_p5_plus(),
            "ring groups before P5 only"
        );
        let data = frame(ctrl.detected().mac().octets(), 128, 3);
        let (_b, seg) = tx_buf(&sim, &data);
        eth.tx
            .transmit(&sim, &[seg], bnxt::TxFlags::default())
            .unwrap();
        sim.tick();
        let d = eth.tx.reap(&sim).expect("tx completion").unwrap();
        assert_eq!((d.freed, d.head, d.error), (1, 1, false));
        let r = eth.rx.receive(&sim).expect("rx completion").unwrap();
        assert_eq!(usize::from(r.len), data.len());
        assert_eq!(read_back(&eth.bufs[usize::from(r.slot)], data.len()), data);
        assert_eq!(sim.with_device(|m, _| m.db_errors()), 0, "{generation:?}");
        assert_eq!(
            sim.with_device(|m, _| m.bad_requests()),
            0,
            "{generation:?}"
        );
        eth.close(&sim, &mut ctrl);
        assert_eq!(ctrl.state(), State::Ready);
        assert_eq!(sim.with_device(|m, _| m.rings()), 0);
        sim.run(ctrl.close(&sim)).unwrap();
        assert_eq!(ctrl.state(), State::Closed);
        assert!(!sim.with_device(|m, _| m.registered()));
    }
}

#[test]
fn p3_rings_every_doorbell_twice() {
    let (sim, mut ctrl) = world(chip(P3));
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    sim.clear_trace();
    let (_b, seg) = tx_buf(&sim, &frame([0xff; 6], 64, 1));
    eth.tx
        .transmit(&sim, &[seg], bnxt::TxFlags::default())
        .unwrap();
    // TX ring 1's doorbell, BAR1 + 0x80, twice with DB_KEY_TX | 1.
    let t = sim.trace();
    assert_eq!(trace::count_writes(&t, bnxt_model::BAR1 + 0x80), 2);
}

#[test]
fn short_command_firmware_takes_requests_by_reference() {
    let (sim, mut ctrl) = world(ModelConfig {
        short_cmd: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.geometry().short_cmd);
    assert!(ctrl.detected().fw_cap.contains(FwCap::SHORT_CMD));
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
    // After VER_GET every request is a short request in the window.
    let t = sim.trace();
    let shorts = trace::writes(&t, 0x0)
        .into_iter()
        .filter(|(_, v)| *v & 0xffff_0000 == 0x4321_0000)
        .count();
    assert_eq!(shorts, 9);
}

#[test]
fn a_narrow_window_sends_long_requests_by_reference() {
    let (sim, mut ctrl) = world(ModelConfig {
        max_req_win_len: 64,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.geometry().max_req_len, 64);
    assert!(!ctrl.geometry().short_cmd);
    // FUNC_DRV_RGTR (112 bytes) did not fit: one short request.
    let t = sim.trace();
    let shorts = trace::writes(&t, 0x0)
        .into_iter()
        .filter(|(_, v)| *v == 0x4321_001d)
        .count();
    assert_eq!(shorts, 1);
    assert_eq!(sim.with_device(|m, _| m.bad_requests()), 0);
}

#[test]
fn a_failed_command_reports_the_firmware_status() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| {
        m.inject(MFault::Fail {
            req_type: rt::FUNC_RESET,
            code: 0x4,
        });
    });
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Hwrm {
            req_type: rt::FUNC_RESET,
            code: HwrmErr::RESOURCE_ALLOC_ERROR
        })
    );
    assert_eq!(e.kind(), Kind::Device);
    assert_eq!(
        ctrl.state(),
        State::New,
        "a status is not a failure of the device"
    );
}

#[test]
fn optional_queries_fail_soft() {
    let (sim, mut ctrl) = world(ModelConfig {
        new_rm: false,
        ..ModelConfig::default()
    });
    sim.with_device(|m, _| {
        m.inject(MFault::Fail {
            req_type: rt::ERROR_RECOVERY_QCFG,
            code: 0x2,
        });
    });
    bring_up(&sim, &mut ctrl);
    let d = ctrl.detected();
    assert!(!d.fw_cap.contains(FwCap::NEW_RM));
    assert!(!d.fw_cap.contains(FwCap::ERROR_RECOVERY));
    assert!(ctrl.health_monitor().is_none());
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("ERROR_RECOVERY") || e.contains("Optional")),
        "{:?}",
        sim.events()
    );
    // reserve is a no-op without the new resource manager
    sim.run(ctrl.reserve(&sim, bnxt::Resources::default()))
        .unwrap();
    assert_eq!(sim.with_device(|m, _| m.reservations()), 0);
}

#[test]
fn ver_get_is_retried_once_after_an_flr() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.with_device(|m, _| {
        m.inject(MFault::Silent {
            req_type: rt::VER_GET,
        });
    });
    bring_up(&sim, &mut ctrl);
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    assert_eq!(&cmds[..2], &[rt::VER_GET, rt::VER_GET]);
    // twice silent: the retry runs out
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.with_device(|m, _| {
        m.inject(MFault::Silent {
            req_type: rt::VER_GET,
        });
        m.inject(MFault::Silent {
            req_type: rt::VER_GET,
        });
    });
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout);
}

#[test]
fn out_of_sequence_responses_are_skipped() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::OutOfSeq));
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.detected().out_of_seq >= 1);
}

#[test]
fn a_response_without_its_valid_byte_times_out_on_it() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.with_device(|m, _| {
        m.inject(MFault::NoValid {
            req_type: rt::FUNC_QCAPS,
        });
    });
    let e = sim.run(ctrl.enable(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::ValidBit {
                    req_type: rt::FUNC_QCAPS
                },
                ..
            }
        ),
        "{e:?}"
    );
    // The channel is usable again: the next command gets its answer.
    sim.run(ctrl.exec(&sim, &bnxt::wire::cmd::FuncQcfg))
        .unwrap();
}

#[test]
fn an_unhealthy_firmware_ends_a_command_wait() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.inject(MFault::Status(0x8003));
        m.inject(MFault::Silent {
            req_type: rt::FUNC_QCFG,
        });
    });
    let e = sim
        .run(ctrl.exec(&sim, &bnxt::wire::cmd::FuncQcfg))
        .unwrap_err();
    assert_eq!(e, Error::Device(Fault::FwUnhealthy { status: 0x8003 }));
}

#[test]
fn link_state_comes_from_port_phy_qcfg_and_events() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let l = sim.run(ctrl.update_link(&sim)).unwrap();
    assert!(l.is_up() && l.full_duplex);
    assert_eq!(l.speed_mbps, 25_000);
    assert!(sim.with_device(|m, cx| m.set_link(cx, false)));
    let n = eth.ev.poll(&sim).expect("event");
    let bnxt::Notice::Event(e) = n else {
        panic!("{n:?}")
    };
    assert_eq!(ctrl.on_event(e), bnxt::Reaction::QueryLink);
    let l = sim.run(ctrl.update_link(&sim)).unwrap();
    assert!(!l.is_up());
    assert!(sim.logs().iter().any(|(_, l)| l == "link down"));
    eth.ev.arm(&sim);
}
