//! Bring-up scenarios against the model: reset, the Admin Queue and its
//! firmware, capabilities, HMC, switch and VSI, rings, link.

mod common;

use common::*;
use hw::error::Kind;
use i40e::ctrl::{LinkChange, State};
use i40e::irq::IntMode;
use i40e::quirks::HwCaps;
use i40e::regs;
use i40e::wire::aq::opc;
use i40e::wire::cmd::{self, LinkSpeed, tc_qmap_decode};
use i40e::{Error, Fault, Invalid, Step, Unsupported, Wait};
use i40e_model::{Fault as MFault, MAIN_VSI_SEID, ModelConfig, QS_HANDLE};

#[test]
fn xl710_probe_learns_what_linux_learns() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mac = bring_up(&sim, &mut ctrl);
    assert_eq!(mac, MAC);
    let d = *ctrl.detected();
    assert_eq!((d.fw.fw_major, d.fw.fw_minor, d.fw.api_minor), (8, 15, 9));
    assert!(d.caps.contains(HwCaps::NVM_READ_REQUIRES_LOCK));
    assert!(
        !d.caps.contains(HwCaps::AQ_SRCTL_ACCESS),
        "XL710 reads through SRCTL"
    );
    assert_eq!((d.func_caps.num_tx_qp, d.func_caps.num_vsis), (64, 384));
    assert_eq!(d.nvm.version, 0x0815);
    assert_eq!(d.nvm.eetrack, 0x8000_2345);
    assert_eq!(d.nvm.oem_ver, 0x0102_0304);
    assert_eq!(d.nvm.sr_words, 2048);
    assert_eq!(d.seids.main_vsi, Some(MAIN_VSI_SEID));
    assert_eq!(d.port_addr, Some(i40e_model::PORT_MAC));
    assert_eq!(ctrl.state(), State::Configured);
    let vsi = *ctrl.vsi().unwrap();
    assert_eq!(
        (vsi.seid, vsi.id, vsi.info.qs_handle[0]),
        (MAIN_VSI_SEID, 3, QS_HANDLE)
    );
    // Firmware holds the queue map and VLAN mode the driver sent.
    let fw = sim.with_device(|m, _| m.vsi());
    assert_eq!(tc_qmap_decode(fw.tc_mapping[0]), (0, 1));
    assert_eq!(
        fw.port_vlan_flags,
        cmd::VSI_PVLAN_MODE_ALL | cmd::VSI_PVLAN_EMOD_NOTHING
    );
    // PF 0 set the switch's promiscuous bit; only link/media/module events.
    sim.with_device(|m, _| {
        assert_eq!(m.switch_flags, Some(cmd::SET_SWITCH_CFG_PROMISC));
        assert!(m.lse(), "link status events on after the switch setup");
        assert_eq!(m.commands.get(&libie::opc::LIST_FUNC_CAPS), Some(&1));
        assert!(m.commands.get(&libie::opc::REQ_RES).copied().unwrap_or(0) >= 4);
    });
    // The HMC: one direct segment descriptor, the FPM bases.
    let h = ctrl.hmc().unwrap();
    assert!(h.is_programmed());
    assert_eq!(
        reg(&sim, regs::glhmc(regs::GLHMC_LANRXBASE, 0).offset),
        64 * 128 / 512
    );
    assert_eq!(reg(&sim, regs::glhmc(regs::GLHMC_LANTXCNT, 0).offset), 64);
}

#[test]
fn x722_reads_the_nvm_through_the_admin_queue() {
    let (sim, mut ctrl) = world(ModelConfig::x722());
    bring_up(&sim, &mut ctrl);
    let d = *ctrl.detected();
    assert!(d.caps.contains(HwCaps::AQ_SRCTL_ACCESS));
    assert_eq!(d.nvm.eetrack, 0x8000_2345);
    sim.with_device(|m, _| assert!(m.commands.get(&opc::NVM_READ).copied().unwrap_or(0) >= 6));
    let sum = sim.run(ctrl.validate_nvm_checksum(&sim)).expect("checksum");
    let stored = sim.with_device(|m, _| m.nvm_mut()[0x3F]);
    assert_eq!(sum, stored);
    let mut words = [0u16; 4];
    sim.run(ctrl.read_nvm(&sim, 0x2D, &mut words)).unwrap();
    assert_eq!(words[..2], [0x2345, 0x8000]);
}

#[test]
fn the_nvm_checksum_is_checked_through_srctl() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.validate_nvm_checksum(&sim)).expect("checksum");
    sim.with_device(|m, _| m.inject(MFault::BadChecksum));
    let e = sim.run(ctrl.validate_nvm_checksum(&sim)).unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::NvmChecksum { .. })),
        "{e:?}"
    );
    let e = sim
        .run(ctrl.read_nvm(&sim, 2040, &mut [0u16; 16]))
        .unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::NvmRange { .. })));
}

#[test]
fn rings_get_their_contexts_and_the_link_comes_up() {
    let (sim, ctrl, tx, rx, _bufs) = live(ModelConfig::default());
    assert_eq!(ctrl.state(), State::Up);
    let t = sim
        .with_device(|m, _| m.tx_context(0))
        .expect("tx queue on");
    assert_eq!(t.base, tx.bus_addr().0 / 128);
    assert_eq!((t.qlen, t.head_wb_ena), (RING as u16, true));
    assert_eq!(t.head_wb_addr, tx.head_wb_addr().0);
    assert_eq!(t.rdylist, QS_HANDLE);
    let r = sim
        .with_device(|m, _| m.rx_context(0))
        .expect("rx queue on");
    assert_eq!(
        (r.base, r.dbuff, r.crcstrip, r.prefena),
        (rx.bus_addr().0 / 128, 16, true, true)
    );
    assert_eq!(r.rxmax, 9728);
    let qtx = reg(&sim, regs::qtx_ctl(0).offset);
    assert_eq!(qtx, regs::QTX_CTL_PF_QUEUE);
    assert!(ctrl.link().up());
    assert_eq!(ctrl.link().speed(), Some(LinkSpeed::G40));
}

#[test]
fn link_loss_and_return_are_reported_by_the_service_task() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, cx| m.set_partner(cx, false));
    assert_eq!(wait_link(&sim, &mut ctrl).unwrap(), Some(LinkChange::Down));
    assert!(!ctrl.link().up());
    sim.with_device(|m, cx| m.set_partner(cx, true));
    assert_eq!(
        wait_link(&sim, &mut ctrl).unwrap(),
        Some(LinkChange::Up(Some(LinkSpeed::G40)))
    );
}

#[test]
fn down_then_up_again() {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    sim.run(ctrl.down(&sim));
    assert_eq!(ctrl.state(), State::Down);
    assert_eq!(reg(&sim, regs::qtx_ena(0).offset), 0);
    assert_eq!(reg(&sim, regs::qrx_ena(0).offset), 0);
    tx.reset();
    rx.reset();
    // up without configured rings is refused.
    assert!(matches!(
        sim.run(ctrl.up(&sim)),
        Err(Error::Invalid(Invalid::NotReady(_)))
    ));
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert_eq!(ctrl.state(), State::Up);
    let f = test_frame(100);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn shutdown_and_rebuild_recover_the_port() {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.shutdown(&sim));
    assert_eq!(ctrl.state(), State::Shutdown);
    sim.with_device(|m, _| assert_eq!(m.commands.get(&libie::opc::Q_SHUTDOWN), Some(&1)));
    assert_eq!(reg(&sim, regs::PF_ATQLEN.offset), 0);
    let old = ctrl.take_hmc().expect("backing pages");
    drop(old);
    // i40e_reset_and_rebuild(): reset, admin queue, caps, HMC, switch.
    bring_up(&sim, &mut ctrl);
    tx.reset();
    rx.reset();
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert_eq!(ctrl.state(), State::Up);
    let (mem, hmc) = ctrl.into_buffers();
    assert!(hmc.is_some());
    drop(mem);
}

#[test]
fn four_queue_pairs_on_msix_vectors() {
    let m = ModelConfig::default();
    let mut c = config(&m);
    c.queue_pairs = 4;
    c.int_mode = IntMode::MsiX;
    let (sim, mut ctrl) = world_with(m, c);
    bring_up(&sim, &mut ctrl);
    let fw = sim.with_device(|m, _| m.vsi());
    assert_eq!(tc_qmap_decode(fw.tc_mapping[0]), (0, 4));
    let mut pairs = Vec::new();
    for q in 0..4 {
        let (tx, mut rx) = rings_on(&sim, &ctrl, q, RING);
        ctrl.configure_tx_ring(&sim, &tx).unwrap();
        ctrl.configure_rx_ring(&sim, &rx).unwrap();
        let bufs = rx_buffers(&sim, 8);
        rx.refill(posted_addrs(&bufs).into_iter());
        rx.ring_doorbell(&sim);
        pairs.push((tx, rx, bufs));
    }
    sim.run(ctrl.up(&sim)).unwrap();
    for q in 0..4usize {
        let r = i40e::regs::Qint(reg(&sim, regs::qint_rqctl(q).offset));
        assert_eq!(r.get(i40e::regs::Qint::MSIX_INDX), q as u32 + 1);
        assert_eq!(reg(&sim, regs::pfint_lnklstn(q).offset), q as u32);
        assert_eq!(reg(&sim, regs::pfint_dyn_ctln(q).offset) & 1, 1);
    }
    // A frame for queue 2's vector.
    let (tx, _, _) = &mut pairs[2];
    let f = test_frame(80);
    let _keep = transmit(&sim, tx, &f);
    assert_eq!(sim.asserted_vectors(), vec![3]);
    let t = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!((t.queue, t.bytes), (2, f));
}

#[test]
fn a_global_reset_in_progress_is_waited_out() {
    let m = ModelConfig {
        global_reset: hw::time::ms(150),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    sim.run(ctrl.reset(&sim)).expect("reset");
    assert!(ctrl.detected().global_reset_seen);
    assert!(sim.now().as_nanos() >= 150_000_000);
    assert!(
        sim.events().iter().any(|e| e.contains("GlobalReset")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn recovery_mode_and_blank_nvm_are_refused() {
    let (sim, mut ctrl) = world(ModelConfig {
        fws1b: 0x30,
        ..ModelConfig::default()
    });
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(matches!(e, Error::Unsupported(Unsupported::RecoveryMode)));
    assert_eq!(ctrl.state(), State::Failed);
    let (sim, mut ctrl) = world(ModelConfig {
        blank_nvm: true,
        ..ModelConfig::default()
    });
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(matches!(e, Error::Unsupported(Unsupported::BlankNvm)));
}

#[test]
fn a_newer_major_api_is_refused() {
    let mut m = ModelConfig::default();
    m.fw.api_major = 2;
    let (sim, mut ctrl) = world(m);
    sim.run(ctrl.reset(&sim)).unwrap();
    let e = sim.run(ctrl.init_adminq(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Unsupported(Unsupported::ApiVersion { major: 2, .. })
    ));
    assert!(
        !ctrl.admin_queue().is_started(),
        "rings shut down on failure"
    );
}

#[test]
fn steps_out_of_order_are_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    assert!(matches!(
        sim.run(ctrl.init_adminq(&sim)),
        Err(Error::Invalid(Invalid::NotReady(Step::AdminQueue)))
    ));
    sim.run(ctrl.reset(&sim)).unwrap();
    assert!(matches!(
        sim.run(ctrl.discover(&sim)),
        Err(Error::Invalid(Invalid::NotReady(Step::AdminQueue)))
    ));
    sim.run(ctrl.init_adminq(&sim)).unwrap();
    assert!(matches!(
        ctrl.hmc_layout(),
        Err(Error::Invalid(Invalid::NotReady(Step::Capabilities)))
    ));
    assert!(matches!(
        sim.run(ctrl.setup_switch(&sim)),
        Err(Error::Invalid(Invalid::NotReady(Step::Hmc)))
    ));
    let _ = Kind::Gone;
    let _ = Wait::AdminReady;
}
