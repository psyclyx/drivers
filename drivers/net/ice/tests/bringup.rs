//! Bring-up against the model: reset, the admin queue, discovery, the
//! package, the VSI and its scheduler branch, queues, interrupts, link.

mod common;

use common::*;
use hw::error::Kind;
use ice::ctrl::{LinkEvent, State};
use ice::regs::{self, ADMINQ};
use ice::wire::aq::{ApiCheck, opc};
use ice::wire::ddp::PkgState;
use ice::wire::sched::elem_type;
use ice::{Error, Fault, Invalid, Unsupported};
use ice_model::{Fault as MFault, ModelConfig, pkg};
use sim::trace::{count_writes, find_write};

#[test]
fn reset_brings_the_admin_queue_up() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    sim.run(ctrl.reset(&sim)).expect("reset");
    assert_eq!(ctrl.state(), State::Reset);
    let d = ctrl.detected();
    assert_eq!(d.fw.api_major, 1);
    assert_eq!(d.api, Some(ApiCheck::Expected));
    assert_eq!(d.admin_init_attempts, 1);
    assert_eq!(d.itr_gran, 2);
    let t = sim.trace();
    assert!(
        find_write(&t, regs::PFGEN_CTRL.offset, |v| v & 1 == 1).is_some(),
        "PF reset requested"
    );
    assert_eq!(reg(&sim, ADMINQ.atqlen.offset), 0x8000_0000 | 16);
    assert_eq!(reg(&sim, ADMINQ.arqt.offset), 15);
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    assert_eq!(
        cmds,
        [libie::opc::GET_VER, opc::CLEAR_PF_CFG, opc::CLEAR_PXE_MODE]
    );
}

#[test]
fn discovery_reads_caps_switch_scheduler_and_mac() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).expect("discover");
    let d = ctrl.detected();
    assert_eq!(d.mac, MAC);
    assert_eq!(d.dev_caps.num_funcs, 2);
    assert_eq!(d.func_caps.common.num_rxq, 64);
    assert_eq!(d.func_caps.common.num_msix_vectors, 32);
    assert_eq!(d.func_caps.guar_num_vsi, 768 / 2);
    assert_eq!(d.nvm.dev_starter, 0x4028);
    assert_eq!(d.nvm.eetrack, 0x8000_5678);
    assert_eq!(d.port.lport, 0);
    assert_eq!(d.sched.res.layers, 9);
    assert_eq!(
        (
            d.sched.sw_entry_layer,
            d.sched.vsi_layer,
            d.sched.qgrp_layer
        ),
        (2, 5, 7)
    );
    // ice_sched_rm_dflt_nodes(): only root and TC 0 remain.
    let nodes = sim.with_device(|m, _| m.sched_nodes());
    let kinds: Vec<u8> = nodes.iter().map(|n| n.3).collect();
    assert_eq!(kinds, [elem_type::ROOT_PORT, elem_type::TC]);
    assert_eq!(ctrl.state(), State::Discovered);
}

#[test]
fn the_package_downloads_in_order_under_the_lock() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    let p = pkg::unsigned(pkg::DEFAULT_VERSION, 5);
    let load = sim.run(ctrl.load_package(&sim, &p)).expect("package");
    assert_eq!(load.state, PkgState::Loaded);
    assert_eq!(load.buffers, 6);
    assert_eq!(load.active.ver, pkg::DEFAULT_VERSION);
    let (n, active) = sim.with_device(|m, _| (m.downloaded().len(), m.active_package()));
    assert_eq!(n, 6);
    assert_eq!(active.unwrap().ver, pkg::DEFAULT_VERSION);
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    let i = cmds.iter().position(|c| *c == opc::DOWNLOAD_PKG).unwrap() - 1;
    assert_eq!(cmds[i], libie::opc::REQ_RES);
    assert_eq!(cmds[i + 1..i + 7], [opc::DOWNLOAD_PKG; 6]);
    // ice_set_vlan_mode() under the lock, the mode cached after it
    assert_eq!(
        cmds[i + 7..i + 21],
        [
            opc::UPLOAD_SECTION,
            opc::GET_VLAN_MODE,
            opc::SET_VLAN_MODE,
            opc::GET_RECIPE,
            opc::ADD_RECIPE,
            opc::GET_RECIPE,
            opc::ADD_RECIPE,
            opc::GET_RECIPE,
            opc::ADD_RECIPE,
            opc::SET_PORT_PARAMS,
            opc::UPDATE_PKG,
            opc::UPDATE_PKG,
            libie::opc::RELEASE_RES,
            opc::GET_VLAN_MODE,
        ]
    );
    // A second load finds the work done (the lock answers "done").
    let again = sim.run(ctrl.load_package(&sim, &p)).expect("reload");
    assert_eq!(again.state, PkgState::SameVersionAlreadyLoaded);
    assert_eq!(again.buffers, 0);
}

#[test]
fn signed_packages_send_signature_and_configuration_runs() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    let p = pkg::signed(pkg::DEFAULT_VERSION, 3);
    let load = sim
        .run(ctrl.load_package(&sim, &p))
        .expect("signed package");
    assert_eq!(load.buffers, 6);
    assert_eq!(load.state, PkgState::Loaded);
}

#[test]
fn signature_refusals_are_retried_then_fatal() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::PkgSignature(3)));
    let p = pkg::default_package();
    let load = sim
        .run(ctrl.load_package(&sim, &p))
        .expect("after three refusals");
    assert_eq!(load.state, PkgState::Loaded);
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::PkgSignature(9)));
    let e = sim.run(ctrl.load_package(&sim, &p)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(Fault::PackageDownload {
                rc: libie::AqRc::Ebadsig,
                ..
            })
        ),
        "{e:?}"
    );
    // The lock was released: firmware accepts a new owner.
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    assert_eq!(cmds.last(), Some(&libie::opc::RELEASE_RES));
}

#[test]
fn a_busy_lock_is_waited_for() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::GlblLockBusy(4)));
    let t0 = sim.now();
    sim.run(ctrl.load_package(&sim, &pkg::default_package()))
        .expect("package");
    assert!(
        sim.now().since(t0) >= hw::time::ms(40),
        "polled every 10 ms"
    );
    assert!(sim.events().iter().any(|e| e.contains("Resource")));
}

#[test]
fn a_preloaded_package_is_not_downloaded_again() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::PkgPreloaded));
    let load = sim
        .run(ctrl.load_package(&sim, &pkg::default_package()))
        .unwrap();
    assert_eq!(load.state, PkgState::SameVersionAlreadyLoaded);
    assert!(sim.with_device(|m, _| m.downloaded().is_empty()));
}

#[test]
fn bad_packages_are_refused_before_anything_is_sent() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    let mut p = pkg::default_package();
    p[0] = 2;
    let e = sim.run(ctrl.load_package(&sim, &p)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::Package { .. })));
    let old = pkg::unsigned(ice::wire::ddp::PkgVer::new(1, 4, 0, 0), 1);
    let e = sim.run(ctrl.load_package(&sim, &old)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::Package { .. })));
    assert!(sim.with_device(|m, _| m.downloaded().is_empty()));
}

#[test]
fn the_vsi_gets_a_scheduler_branch_and_filters() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up_with(&sim, &mut ctrl, 4);
    let v = *ctrl.vsi().unwrap();
    assert_eq!(v.rxq, (0, 4));
    assert_eq!(ctrl.state(), State::Ready);
    // layers 2..=7 got one generic node each, chained.
    let nodes = sim.with_device(|m, _| m.sched_nodes());
    for layer in 2..=7u8 {
        assert_eq!(
            nodes.iter().filter(|n| n.2 == layer).count(),
            1,
            "layer {layer}"
        );
    }
    assert_eq!(nodes.iter().find(|n| n.0 == v.qgrp).unwrap().2, 7);
    let rules = sim.with_device(|m, _| m.rules().to_vec());
    assert_eq!(rules.len(), 2);
    assert_eq!(rules[0].dst, MAC);
    assert_eq!(rules[1].dst, [0xff; 6]);
    assert_eq!(rules[0].vsi(), v.num);
    let e = sim.run(ctrl.add_vsi(&sim, 0, 1)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::NotReady { .. })));
}

#[test]
fn queues_start_in_firmware_and_hardware() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up_with(&sim, &mut ctrl, 2);
    let (mut tx, rx, _bufs) = queue_pair(&sim, &mut ctrl, 1);
    let node = tx.node().unwrap();
    assert_eq!(node.parent, ctrl.vsi().unwrap().qgrp);
    assert_eq!(
        sim.with_device(|m, _| m.tx_queues()),
        [(1, node.teid, node.parent)]
    );
    assert_eq!(reg(&sim, regs::qrx_ctrl(1).offset) & 4, 4);
    assert_eq!(reg(&sim, regs::qrx_tail(1).offset), 56);
    let ctx = sim.with_device(|m, _| {
        let mut d = [0u32; 8];
        for (i, w) in d.iter_mut().enumerate() {
            *w = m.reg(regs::qrx_context(i, 1).offset);
        }
        ice::wire::ctx::RxqCtx::from_dwords(&d)
    });
    assert_eq!(ctx.base << 7, rx.bus_addr().0);
    assert_eq!((ctx.qlen, ctx.dbuf, ctx.dsize, ctx.prefena), (64, 16, 1, 1));
    sim.run(ctrl.stop_tx_queue(&sim, &mut tx)).unwrap();
    assert!(tx.node().is_none());
    assert_eq!(sim.with_device(|m, _| m.tx_queues()), []);
    sim.run(ctrl.disable_rx_queue(&sim, 1)).unwrap();
    assert_eq!(reg(&sim, regs::qrx_ctrl(1).offset) & 4, 0);
    // Queues outside the VSI are refused.
    let mut far =
        ice::tx::TxQueue::new(sim.alloc(64 * 16, 4096), ctrl.mmio_handle(), 9, 64, 8160).unwrap();
    assert!(matches!(
        sim.run(ctrl.start_tx_queue(&sim, &mut far)),
        Err(Error::Invalid(Invalid::QueueIndex(9)))
    ));
}

#[test]
fn too_many_queues_for_one_group_are_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    let e = sim.run(ctrl.add_vsi(&sim, 0, 9)).unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::TooManyQueues { want: 9, max: 8 })
    ));
}

#[test]
fn link_comes_up_through_an_event() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    assert!(ctrl.detected().link.up());
    assert_eq!(
        ctrl.detected().link.speed(),
        Some(ice::wire::link::Speed::G25)
    );
    // pull the cable: an event on the admin receive queue, on the misc vector
    sim.with_device(|m, cx| m.set_partner(cx, false));
    assert_eq!(sim.asserted_vectors(), [0]);
    let irq = ctrl.irq_handle(0);
    let ev = ctrl.on_irq(irq.take_irq());
    assert!(ev.control_queues);
    let s = ctrl.service(&sim).unwrap();
    assert_eq!(s.link, LinkEvent::Down);
    assert_eq!(s.events, 1);
    irq.rearm();
    assert_eq!(sim.asserted_vectors(), []);
    sim.with_device(|m, cx| m.set_partner(cx, true));
    let s = ctrl.service(&sim).unwrap();
    assert!(matches!(s.link, LinkEvent::Up { .. }));
}

#[test]
fn e830_and_e823_bring_up() {
    for cfg in [ModelConfig::e830(), ModelConfig::e823()] {
        let (sim, mut ctrl) = world(cfg.clone());
        bring_up(&sim, &mut ctrl);
        let _ = queue_pair(&sim, &mut ctrl, 0);
        assert_eq!(ctrl.state(), State::Ready, "{:#x}", cfg.device);
    }
    let (_, ctrl) = world(ModelConfig::e823());
    assert!(ctrl.info().sideband);
}

#[test]
fn the_e830_reads_long_link_status_and_its_own_segment() {
    let (sim, mut ctrl) = world(ModelConfig::e830());
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(ctrl.info().api, (1, 7));
    sim.run(ctrl.discover(&sim)).unwrap();
    let only_e810 = pkg::package(&[pkg::ice_segment(
        ice::wire::ddp::seg_type::ICE_E810,
        ice::wire::ddp::PkgVer::new(1, 0, 0, 0),
        &pkg::config_buffers(pkg::DEFAULT_VERSION, 1),
    )]);
    let e = sim.run(ctrl.load_package(&sim, &only_e810)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::Package { .. })));
}

#[test]
fn shutdown_and_global_reset() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.global_reset(&sim, false)).expect("core reset");
    assert_eq!(ctrl.state(), State::New);
    assert!(sim.with_device(|m, _| m.active_package()).is_none());
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.shutdown(&sim));
    assert_eq!(ctrl.state(), State::Stopped);
    assert_eq!(reg(&sim, ADMINQ.atqlen.offset), 0);
    assert!(sim.with_device(|m, _| m.commands().contains(&libie::opc::Q_SHUTDOWN)));
    assert_eq!(count_writes(&sim.trace(), regs::GLGEN_RTRIG.offset), 1);
}

#[test]
fn unsupported_firmware_api_is_refused() {
    let cfg = ModelConfig {
        fw: Some(ice::wire::aq::Version {
            api_major: 2,
            api_minor: 0,
            ..ice::wire::aq::Version::default()
        }),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Unsupported(Unsupported::FirmwareApi { major: 2, .. })
    ));
    assert_eq!(e.kind(), Kind::Unsupported);
    assert_eq!(ctrl.state(), State::Failed);
}
