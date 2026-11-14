//! Controller bring-up, link detection, interrupt configuration, receive
//! filtering and shutdown against the 82574L model.

mod common;

use common::*;
use pure_e1000e::ctrl::{Config, LinkEvent, RxMode, State};
use pure_e1000e::irq::IntMode;
use pure_e1000e::mac::{Duplex, Speed};
use pure_e1000e::regs::{self, Ctrl, CtrlExt, Icr, Rctl, Tctl};
use pure_e1000e::{Error, MacType, PciId, Quirks};
use pure_e1000e_model::ModelConfig;
use pure_hw::Mmio;
use pure_sim::{Access, Level};

#[test]
fn attach_only_reads() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    assert_eq!(ctrl.mac().mac_type, MacType::I82574);
    assert!(ctrl.quirks().contains(Quirks::HAS_MSIX));
    assert!(ctrl.quirks().contains(Quirks::CHECK_PHY_HANG));
    let writes = sim
        .trace()
        .iter()
        .filter(|a| matches!(a, Access::Write { .. }))
        .count();
    assert_eq!(writes, 0, "Controller::new must not write registers");
}

#[test]
fn unknown_device_is_refused() {
    assert!(Config::for_pci(PciId::new(0x8086, 0xffff)).is_err());
    assert!(Config::for_pci(PciId::new(0x1234, 0x10d3)).is_err());
}

#[test]
fn reset_reads_nvm_and_mac() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mac = bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Reset);
    assert_eq!(mac, MAC);
    assert_eq!(ctrl.mac().addr, MAC);
    assert_eq!(ctrl.mac().perm_addr, MAC);
    // The PHY was identified from PHYSID1/2; e1000_get_phy_id_82571() keeps
    // the revision nibble in the id on 82574/82583.
    assert_eq!(ctrl.phy().id, ModelConfig::default().phy_id);
    assert_eq!(ctrl.phy().revision, 1);
    // RAR[0] holds the address with AV.
    let (lo, hi) = pure_e1000e::mac::rar_words(&MAC);
    sim.with_device(|m, _| {
        assert_eq!(m.reg(regs::ral(0).offset), lo);
        assert_eq!(m.reg(regs::rah(0).offset), hi.0);
    });
    // e1000e_reset(): CTRL.RST, then the PBA and flow-control watermarks.
    let trace = sim.trace();
    let rst = find_write(&trace, regs::CTRL.offset, |v| {
        Ctrl(v as u32).is_set(Ctrl::RST)
    })
    .expect("CTRL.RST");
    let fcrth = find_write(&trace, regs::FCRTH.offset, |_| true).expect("FCRTH");
    assert!(rst < fcrth, "watermarks are programmed after the reset");
    assert!(ctrl.mac().fc.high_water > ctrl.mac().fc.low_water);
    // Every log line carries the prefix.
    for (_, line) in sim.logs() {
        assert!(line.starts_with("e1000e: "), "{line}");
    }
}

#[test]
fn link_comes_up_through_the_watchdog() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert_eq!(ctrl.state(), State::Up);
    // Autoneg takes the model 500 ms; the transmitter stays off until then.
    let ev = sim.run(ctrl.watchdog(&sim)).unwrap();
    assert_eq!(ev, LinkEvent::NoChange);
    assert!(!ctrl.link().up);
    sim.with_device(|m, _| assert!(!Tctl(m.reg(regs::TCTL.offset)).is_set(Tctl::EN)));
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert_eq!(
        ev,
        LinkEvent::Up {
            speed: Speed::S1000,
            duplex: Duplex::Full
        }
    );
    assert!(ctrl.link().up);
    assert_eq!(ctrl.link().speed, Some(Speed::S1000));
    sim.with_device(|m, _| assert!(Tctl(m.reg(regs::TCTL.offset)).is_set(Tctl::EN)));
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Info && s.contains("NIC Link is Up 1000 Mbps"))
    );
    // Steady state: nothing to report.
    sim.advance(ms(2000));
    assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap(), LinkEvent::NoChange);
}

#[test]
fn link_flaps_are_reported_in_order() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    for i in 0..3 {
        sim.with_device(|m, _| m.set_link(false));
        sim.tick();
        // LSC lands in ICR; handle_icr marks the link for re-check.
        let ev = ctrl.handle_icr(&sim);
        assert!(ev.link_change, "flap {i}: LSC expected");
        assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap(), LinkEvent::Down);
        assert!(!ctrl.link().up);
        sim.with_device(|m, _| m.set_link(true));
        // Autoneg again: LSC only once the model completes it.
        sim.advance(ms(600));
        sim.tick();
        assert!(
            ctrl.handle_icr(&sim).link_change,
            "flap {i}: LSC on link up"
        );
        let ev = wait_link(&sim, &mut ctrl).unwrap();
        assert!(matches!(ev, LinkEvent::Up { .. }), "flap {i}: {ev:?}");
    }
    let downs = sim
        .logs()
        .iter()
        .filter(|(_, s)| s.contains("Link is Down"))
        .count();
    assert_eq!(downs, 3);
}

#[test]
fn link_lost_before_first_up() {
    let cfg = ModelConfig {
        link_up: false,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &rx_buffers(&sim, 4));
    assert_eq!(wait_link(&sim, &mut ctrl).unwrap(), LinkEvent::NoChange);
    sim.with_device(|m, _| m.set_link(true));
    assert!(matches!(
        wait_link(&sim, &mut ctrl).unwrap(),
        LinkEvent::Up { .. }
    ));
}

#[test]
fn msix_vectors_and_itr_are_programmed() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.config().int_mode, IntMode::MsiX);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &rx_buffers(&sim, 4));
    sim.with_device(|m, _| {
        let ivar = regs::Ivar(m.reg(regs::IVAR.offset));
        assert_eq!(ivar.get(regs::Ivar::RXQ0), 0x8);
        assert_eq!(ivar.get(regs::Ivar::TXQ0), 0x8 | 1);
        assert_eq!(ivar.get(regs::Ivar::OTHER), 0x8 | 2);
        assert!(ivar.is_set(regs::Ivar::TX_INT_EVERY_WB));
        let ce = CtrlExt(m.reg(regs::CTRL_EXT.offset));
        assert!(ce.is_set(CtrlExt::PBA_CLR) && ce.is_set(CtrlExt::EIAME));
        // 20000 interrupts/s -> 1e9 / (20000 * 256) = 195 in 256 ns units.
        assert_eq!(m.reg(regs::eitr_82574(0).offset), 195);
        assert_eq!(m.reg(regs::eitr_82574(1).offset), 195);
        // RXQ0/TXQ0 auto-cleared, OTHER and the LSC-class causes unmasked.
        let ims = Icr(m.reg(regs::IMS.offset));
        assert!(
            ims.is_set(Icr::RXQ0)
                && ims.is_set(Icr::TXQ0)
                && ims.is_set(Icr::OTHER)
                && ims.is_set(Icr::LSC)
        );
        assert_eq!(m.reg(regs::EIAC_82574.offset), ctrl.eiac_mask().0);
    });
    // up() triggers an LSC so the first watchdog runs: the "other" vector fires.
    assert!(sim.irq_asserted());
    let vectors = sim.asserted_vectors();
    assert_eq!(vectors, vec![2]);
    let ev = ctrl.handle_icr(&sim);
    assert!(ev.asserted && ev.link_change);
    assert!(!sim.irq_asserted());
}

#[test]
fn legacy_interrupt_mode_uses_itr() {
    let mut config = Config::for_pci(QEMU_ID).unwrap();
    config.int_mode = IntMode::Legacy;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &config);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &rx_buffers(&sim, 4));
    sim.with_device(|m, _| {
        assert_eq!(m.reg(regs::ITR.offset), 195);
        assert_eq!(m.reg(regs::IVAR.offset), 0);
        assert!(CtrlExt(m.reg(regs::CTRL_EXT.offset)).is_set(CtrlExt::IAME));
        assert_eq!(m.reg(regs::IMS.offset), Icr::ENABLE_MASK.0);
    });
    // Adaptive moderation: a bulk Rx sample lowers the rate.
    ctrl.update_itr(&sim, 0, 0, 100, 150_000);
    sim.with_device(|m, _| assert!(m.reg(regs::ITR.offset) > 195));
}

#[test]
fn rx_mode_programs_filters() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    // Two addresses whose hashes differ (the hash is taken from the low
    // bytes, so 01:00:5e:00:00:01 and 33:33:00:00:00:01 would collide).
    let mcast = [
        [0x01, 0x00, 0x5e, 0x00, 0x00, 0x01],
        [0x33, 0x33, 0x00, 0x00, 0x00, 0x02],
    ];
    let ucast = [[0x02, 0x00, 0x00, 0x00, 0x00, 0x99]];
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            multicast: &mcast,
            unicast: &ucast,
            ..RxMode::default()
        },
    );
    sim.with_device(|m, _| {
        let rctl = Rctl(m.reg(regs::RCTL.offset));
        assert!(!rctl.is_set(Rctl::UPE) && !rctl.is_set(Rctl::MPE));
        let set: u32 = (0..128)
            .map(|i| m.reg(regs::mta(i).offset).count_ones())
            .sum();
        assert_eq!(set, 2, "two multicast hash bits");
        // e1000e_write_uc_addr_list(): spare RARs are filled from the top.
        let top = usize::from(ctrl.mac().rar_entry_count) - 1;
        let (lo, hi) = pure_e1000e::mac::rar_words(&ucast[0]);
        assert_eq!(m.reg(regs::ral(top).offset), lo);
        assert_eq!(m.reg(regs::rah(top).offset), hi.0);
        // Spare RARs beyond the list are cleared.
        assert_eq!(m.reg(regs::rah(top - 1).offset), 0);
        assert_eq!(m.reg(regs::rah(1).offset), 0);
    });
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            promiscuous: true,
            ..RxMode::default()
        },
    );
    sim.with_device(|m, _| {
        let rctl = Rctl(m.reg(regs::RCTL.offset));
        assert!(rctl.is_set(Rctl::UPE) && rctl.is_set(Rctl::MPE));
    });
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            all_multicast: true,
            ..RxMode::default()
        },
    );
    sim.with_device(|m, _| {
        let rctl = Rctl(m.reg(regs::RCTL.offset));
        assert!(!rctl.is_set(Rctl::UPE) && rctl.is_set(Rctl::MPE));
    });
}

#[test]
fn down_quiesces_and_up_recovers() {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    sim.run(ctrl.down(&sim));
    assert_eq!(ctrl.state(), State::Down);
    assert!(!ctrl.link().up);
    // 82574: FLAG2_NO_DISABLE_RX, so e1000e_down leaves RCTL.EN alone.
    assert!(ctrl.quirks().contains(Quirks::NO_DISABLE_RX));
    sim.with_device(|m, _| {
        assert!(Rctl(m.reg(regs::RCTL.offset)).is_set(Rctl::EN));
        assert!(!Tctl(m.reg(regs::TCTL.offset)).is_set(Tctl::EN));
        assert_eq!(m.reg(regs::IMS.offset), 0);
    });
    tx.reset();
    rx.reset();
    // Linux: e1000e_down then e1000e_reset then e1000e_up.
    sim.run(ctrl.reset(&sim)).unwrap();
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert!(matches!(
        wait_link(&sim, &mut ctrl).unwrap(),
        LinkEvent::Up { .. }
    ));
    let f = test_frame(100);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()).as_deref(),
        Some(f.as_slice())
    );
    assert!(tx.reclaim(&sim, &h).is_some());
}

#[test]
fn phy_registers_are_reachable_through_the_controller() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let id1 = sim.run(ctrl.read_phy(&sim, 2)).unwrap();
    assert_eq!(u32::from(id1), ModelConfig::default().phy_id >> 16);
    sim.run(ctrl.write_phy(&sim, 0x1D, 0x1234)).unwrap();
    assert_eq!(sim.run(ctrl.read_phy(&sim, 0x1D)).unwrap(), 0x1234);
    // The MDIO ownership flag is released after each access.
    sim.with_device(|m, _| {
        assert!(
            !regs::ExtcnfCtrl(m.reg(regs::EXTCNF_CTRL.offset)).is_set(regs::ExtcnfCtrl::SWFLAG)
        );
    });
    // NVM words through the controller.
    let mut w = [0u16; 3];
    sim.run(ctrl.read_nvm(&sim, 0, &mut w)).unwrap();
    assert_eq!(w, [0x5452, 0x1200, 0x5634]);
    assert!(matches!(
        sim.run(ctrl.read_nvm(&sim, 63, &mut w)),
        Err(Error::NvmBounds { .. })
    ));
}

#[test]
fn mmio_handle_is_bar0() {
    let (sim, ctrl) = world(ModelConfig::default());
    let h = ctrl.mmio_handle();
    assert_eq!(h.read(regs::STATUS).0, sim.mmio().read(regs::STATUS).0);
    assert_eq!(
        h.read(regs::PBA).0,
        sim.with_device(|m, _| m.reg(regs::PBA.offset))
    );
}

#[test]
fn for_pci_config_reads_the_id() {
    use pure_sim::pci::ConfigBytes;
    let pci = ConfigBytes::new().with_id(QEMU_ID);
    let cfg = Config::for_pci_config(&pci).expect("e1000_pci_tbl binds the 82574L");
    assert_eq!(cfg.pci_id, QEMU_ID);
    assert_eq!(cfg.board.mac, Config::for_pci(QEMU_ID).unwrap().board.mac);
    let unknown = ConfigBytes::new().with_id(PciId::new(0x8086, 0x0001));
    assert!(matches!(
        Config::for_pci_config(&unknown),
        Err(Error::Invalid(pure_e1000e::error::Invalid::UnknownDevice(
            _
        )))
    ));
}

#[test]
fn flush_desc_rings_reads_hang_state_from_config_space() {
    use pure_sim::pci::ConfigBytes;
    let (sim, mut ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let pci = ConfigBytes::new().with_id(QEMU_ID);
    // Not in the faulty state: only the MULR fix bit is set, nothing flushed.
    sim.clear_trace();
    sim.run(ctrl.flush_desc_rings(&sim, &mut tx, &pci)).unwrap();
    assert_ne!(
        sim.with_device(|m, _| m.reg(regs::FEXTNVM11.offset))
            & regs::ich::FEXTNVM11_DISABLE_MULR_FIX,
        0
    );
    assert!(sim.with_device(|m, _| m.take_transmitted()).is_none());
    assert_eq!(count_writes(&sim.trace(), regs::RCTL.offset), 0);
    assert_eq!(tx.in_flight(), 0);
    // FLUSH_DESC_REQUIRED: one 512-byte descriptor through the Tx ring, the
    // word re-read (still set), so the Rx ring is flushed too: RCTL.EN off,
    // RXDCTL reprogrammed, RCTL.EN on, off.
    pci.set16(regs::PCICFG_DESC_RING_STATUS, regs::FLUSH_DESC_REQUIRED);
    sim.clear_trace();
    sim.run(ctrl.flush_desc_rings(&sim, &mut tx, &pci)).unwrap();
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("the flush descriptor was transmitted");
    assert_eq!(sent.len(), 512);
    assert_eq!(count_writes(&sim.trace(), regs::RCTL.offset), 3);
    assert_eq!(count_writes(&sim.trace(), regs::rxdctl(0).offset), 1);
    assert!(!Rctl(sim.with_device(|m, _| m.reg(regs::RCTL.offset))).is_set(Rctl::EN));
}
