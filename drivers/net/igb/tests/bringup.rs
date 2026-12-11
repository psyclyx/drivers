//! Controller bring-up, link detection, interrupt configuration, receive
//! filtering and shutdown against the 82576 model.

mod common;

use common::*;
use igb::ctrl::{Config, LinkEvent, RxMode, State};
use igb::irq::{self, IntMode};
use igb::mac::{Duplex, FcMode, Speed};
use igb::phy::{PhyKind, id as phy_id};
use igb::quirks::{MacType, dev_id};
use igb::regs::{self, Ctrl, CtrlExt, Gpie, Icr, Rctl, Srrctl, Tctl, Txdctl, Vmolr};
use igb::{Error, PciId, PciKey};
use igb_model::{ModelConfig, pci_config};
use sim::Access;

#[test]
fn attach_only_reads() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    assert_eq!(ctrl.mac().mac_type, MacType::I82576);
    assert_eq!(ctrl.board().func, 0);
    let writes = sim
        .trace()
        .iter()
        .filter(|a| matches!(a, Access::Write { .. }))
        .count();
    assert_eq!(writes, 0, "Controller::new must not write registers");
}

#[test]
fn unknown_device_is_refused() {
    assert!(Config::for_pci(PciKey::new(PciId::new(0x8086, 0xffff))).is_none());
    assert!(Config::for_pci(PciKey::new(PciId::new(0x1234, 0x10c9))).is_none());
}

#[test]
fn for_pci_config_reads_the_id() {
    let pci = pci_config(&ModelConfig::default());
    let c = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    assert_eq!(c.key.id, QEMU_ID);
    assert_eq!(c.board.mac, MacType::I82576);
    assert_eq!(c.int_mode, IntMode::MsiX);
}

#[test]
fn serdes_and_sgmii_ports_are_honestly_unsupported() {
    let sim = sim::Sim::new(
        igb_model::IgbModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| {
        let v = CtrlExt(m.reg(regs::CTRL_EXT.offset))
            .with(CtrlExt::LINK_MODE, CtrlExt::LINK_MODE_SGMII)
            .0;
        m.set_reg(regs::CTRL_EXT.offset, v);
    });
    let r = Igb::new(sim.mmio(), config());
    assert!(matches!(r, Err(Error::Unsupported(_))));
    let mut c = config();
    c.board =
        igb::quirks::board_for(PciKey::new(PciId::new(0x8086, dev_id::I82576_SERDES))).unwrap();
    sim.with_device(|m, _| {
        let v = CtrlExt(m.reg(regs::CTRL_EXT.offset))
            .with(CtrlExt::LINK_MODE, CtrlExt::LINK_MODE_PCIE_SERDES)
            .0;
        m.set_reg(regs::CTRL_EXT.offset, v);
    });
    assert!(matches!(
        Igb::new(sim.mmio(), c),
        Err(Error::Unsupported(_))
    ));
}

#[test]
fn reset_identifies_the_phy_and_reads_the_mac() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mac = bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Reset);
    assert_eq!(mac, MAC);
    assert_eq!(ctrl.mac().addr, MAC);
    assert_eq!(ctrl.mac().perm_addr, MAC);
    assert_eq!(ctrl.phy().id, phy_id::IGP03E1000_E);
    assert_eq!(ctrl.phy().kind, PhyKind::Igp3);
    // igb_reset(): RXPBS 64 KiB on the 82576, watermarks from it.
    assert_eq!(ctrl.pba_kb(), 64);
    let (hi, lo) = igb::mac::fc_thresholds(64, 1526);
    assert_eq!(
        (ctrl.mac().fc.high_water, ctrl.mac().fc.low_water),
        (hi, lo)
    );
    // NVM word 0x0F asks for symmetric pause.
    assert_eq!(ctrl.mac().fc.requested, Some(FcMode::Full));
    // RAR[0] holds the address with AV (and the PF pool bit on the 82576).
    let (lo, hi) = igb::mac::rar_words(&MAC);
    assert_eq!(reg(&sim, regs::ral(0).offset), lo);
    let rah = regs::Rah(reg(&sim, regs::rah(0).offset));
    assert_eq!(rah.get(regs::Rah::RAH), hi.get(regs::Rah::RAH));
    assert!(rah.is_set(regs::Rah::AV));
    assert_eq!(rah.get(regs::Rah::POOL), 1);
    // igb_reset_hw_82575(): IMC, RCTL=0, TCTL=PSP before CTRL.RST; the
    // watermarks after it (init_hw -> setup_link).
    let trace = sim.trace();
    let master = find_write(&trace, regs::CTRL.offset, |v| {
        Ctrl(v as u32).is_set(Ctrl::GIO_MASTER_DISABLE)
    })
    .expect("GIO master disable");
    let rctl0 = find_write(&trace, regs::RCTL.offset, |v| v == 0).expect("RCTL=0");
    let rst = find_write(&trace, regs::CTRL.offset, |v| {
        Ctrl(v as u32).is_set(Ctrl::RST)
    })
    .expect("CTRL.RST");
    let slu = find_write(&trace, regs::CTRL.offset, |v| {
        Ctrl(v as u32).is_set(Ctrl::SLU)
    })
    .expect("CTRL.SLU");
    let fcrth = find_write(&trace, regs::FCRTH.offset, |_| true).expect("FCRTH");
    let vet = find_write(&trace, regs::VET.offset, |v| v == 0x8100).expect("VET");
    assert!(master < rctl0 && rctl0 < rst && rst < slu && slu < fcrth && fcrth < vet);
    // No log line carries a hand-typed prefix: the sink adds `igb`.
    for (_, line) in sim.logs() {
        assert!(!line.starts_with("igb"), "{line}");
    }
}

#[test]
fn second_reset_does_not_reidentify() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.clear_trace();
    sim.run(ctrl.reset(&sim)).unwrap();
    // PHY_ID1 is register 2: an MDIC read with REG=2 would show up.
    let id_reads = writes(&sim.trace(), regs::MDIC.offset)
        .iter()
        .filter(|(_, v)| {
            let m = regs::Mdic(*v as u32);
            m.get(regs::Mdic::REG) == 2 && m.get(regs::Mdic::OP) == regs::Mdic::OP_READ
        })
        .count();
    assert_eq!(id_reads, 0);
}

#[test]
fn link_comes_up_through_the_watchdog() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert_eq!(ctrl.state(), State::Up);
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert_eq!(
        ev,
        LinkEvent::Up {
            speed: Speed::M1000,
            duplex: Duplex::Full
        }
    );
    assert!(ctrl.link().up);
    assert_eq!(ctrl.tx_timeout_factor(), 1);
    // Flow control resolved from both advertisements: symmetric pause.
    assert_eq!(ctrl.mac().fc.current, FcMode::Full);
    let c = Ctrl(reg(&sim, regs::CTRL.offset));
    assert!(c.is_set(Ctrl::RFCE) && c.is_set(Ctrl::TFCE));
    // A quiet second tick.
    assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap().0, LinkEvent::NoChange);
}

#[test]
fn link_flaps_are_reported_in_order() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.set_link(false));
    sim.tick();
    let ev = irq(&ctrl).take_irq();
    ctrl.on_irq(ev);
    assert!(ev.asserted && ev.link_change, "LSC on link loss: {ev:?}");
    assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap().0, LinkEvent::Down);
    assert!(!ctrl.link().up);
    sim.with_device(|m, _| m.set_link(true));
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert!(matches!(ev, LinkEvent::Up { .. }), "{ev:?}");
}

#[test]
fn configure_programs_rings_like_igb_configure_rx_ring() {
    let (sim, ctrl, tx, rx, _bufs) = live(ModelConfig::default());
    let base = rx.bus_addr().0;
    assert_eq!(reg(&sim, regs::rdbal(0).offset), base as u32);
    assert_eq!(reg(&sim, regs::rdlen(0).offset), RING * 16);
    assert_eq!(reg(&sim, regs::tdbal(0).offset), tx.bus_addr().0 as u32);
    assert_eq!(reg(&sim, regs::tdlen(0).offset), RING * 16);
    let s = Srrctl(reg(&sim, regs::srrctl(0).offset));
    assert_eq!(s.get(Srrctl::BSIZEPKT), 2);
    assert_eq!(s.get(Srrctl::BSIZEHDR), 4);
    assert_eq!(s.get(Srrctl::DESCTYPE), Srrctl::DESCTYPE_ADV_ONEBUF);
    assert!(!s.is_set(Srrctl::DROP_EN));
    // Legacy mode: WTHRESH 4 for Rx, 16 for Tx (IGB_*_WTHRESH).
    let rxd = regs::Rxdctl(reg(&sim, regs::rxdctl(0).offset));
    assert_eq!(
        (
            rxd.get(regs::Rxdctl::PTHRESH),
            rxd.get(regs::Rxdctl::HTHRESH),
            rxd.get(regs::Rxdctl::WTHRESH)
        ),
        (8, 8, 4)
    );
    assert!(rxd.is_set(regs::Rxdctl::QUEUE_ENABLE));
    let txd = Txdctl(reg(&sim, regs::txdctl(0).offset));
    assert_eq!(txd.get(Txdctl::WTHRESH), 16);
    assert!(txd.is_set(Txdctl::QUEUE_ENABLE));
    let rctl = Rctl(reg(&sim, regs::RCTL.offset));
    assert!(rctl.is_set(Rctl::EN) && rctl.is_set(Rctl::BAM) && rctl.is_set(Rctl::SECRC));
    assert!(rctl.is_set(Rctl::LPE) && rctl.is_set(Rctl::VFE));
    assert!(!rctl.is_set(Rctl::UPE) && !rctl.is_set(Rctl::MPE));
    let tctl = Tctl(reg(&sim, regs::TCTL.offset));
    assert!(tctl.is_set(Tctl::EN) && tctl.is_set(Tctl::PSP) && tctl.is_set(Tctl::RTLC));
    assert_eq!(tctl.get(Tctl::CT), 15);
    assert_eq!(tctl.get(Tctl::COLD), 63);
    // The PF pool accepts untagged and broadcast frames.
    let v = Vmolr(reg(&sim, regs::vmolr(0).offset));
    assert!(v.is_set(Vmolr::AUPE) && v.is_set(Vmolr::BAM) && v.is_set(Vmolr::LPE));
    assert_eq!(reg(&sim, regs::RLPML.offset), 1536);
    // RSS on (one queue), RXCSUM.PCSD so the hash lands in the descriptor.
    let mrqc = regs::Mrqc(reg(&sim, regs::MRQC.offset));
    assert_eq!(mrqc.get(regs::Mrqc::ENABLE), regs::Mrqc::ENABLE_RSS_MQ);
    assert!(regs::Rxcsum(reg(&sim, regs::RXCSUM.offset)).is_set(regs::Rxcsum::PCSD));
    // DRV_LOAD tells firmware we are here.
    assert!(CtrlExt(reg(&sim, regs::CTRL_EXT.offset)).is_set(CtrlExt::DRV_LOAD));
    // Tx queue disable precedes the ring programming (igb_configure_tx()).
    let trace = sim.trace();
    let off = find_write(&trace, regs::txdctl(0).offset, |v| v == 0).unwrap();
    let base_w = find_write(&trace, regs::tdbal(0).offset, |_| true).unwrap();
    assert!(off < base_w);
    assert_eq!(ctrl.state(), State::Up);
}

#[test]
fn legacy_interrupts_route_queue_pair_zero_to_vector_zero() {
    let (sim, ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    let e = irq::ivar_entry(igb::quirks::IvarScheme::ColumnMajor, 0, false).unwrap();
    assert_eq!(irq::ivar_vector(reg(&sim, e.reg.offset), e.shift), Some(0));
    let e = irq::ivar_entry(igb::quirks::IvarScheme::ColumnMajor, 0, true).unwrap();
    assert_eq!(irq::ivar_vector(reg(&sim, e.reg.offset), e.shift), Some(0));
    // IMS = IMS_ENABLE_MASK | DRSTA, and the same in IAM (an ICR read
    // auto-masks; re-arm as the poll loop would).
    irq(&ctrl).rearm_queue(1);
    let want = Icr(Icr::ENABLE_MASK.0).with(Icr::DRSTA, 1).0;
    assert_eq!(reg(&sim, regs::IMS.offset) & want, want);
    assert_eq!(reg(&sim, regs::IAM.offset), want);
    // EITR(0) holds the starting interval with CNT_IGNR.
    assert_eq!(
        reg(&sim, regs::eitr(0).offset),
        irq::eitr_value(MacType::I82576, irq::START_ITR)
    );
    assert_eq!(ctrl.itr_val(), irq::START_ITR);
}

#[test]
fn msix_layout_matches_igb_configure_msix() {
    let mut c = config();
    c.int_mode = IntMode::MsiX;
    let (sim, ctrl, mut tx, _rx, _bufs) = live_with(ModelConfig::default(), c);
    let gpie = Gpie(reg(&sim, regs::GPIE.offset));
    assert!(gpie.is_set(Gpie::MSIX_MODE) && gpie.is_set(Gpie::EIAME) && gpie.is_set(Gpie::NSICR));
    assert_eq!(reg(&sim, regs::IVAR_MISC.offset), 0x80 << 8);
    // Other causes on vector 0, queue pair 0 on vector 1.
    assert_eq!(ctrl.eims_enable_mask(), 0b11);
    let e = irq::ivar_entry(igb::quirks::IvarScheme::ColumnMajor, 0, false).unwrap();
    assert_eq!(irq::ivar_vector(reg(&sim, e.reg.offset), e.shift), Some(1));
    assert_eq!(reg(&sim, regs::EIMS.offset) & 0b11, 0b11);
    assert_eq!(reg(&sim, regs::EIAC.offset) & 0b11, 0b11);
    // WTHRESH 1 on an 82576 with MSI-X.
    assert_eq!(
        Txdctl(reg(&sim, regs::txdctl(0).offset)).get(Txdctl::WTHRESH),
        1
    );
    // A transmit completion asserts vector 1.
    let f = test_frame(100);
    let (_b, _h) = transmit(&sim, &mut tx, &f);
    sim.tick();
    assert!(
        sim.asserted_vectors().contains(&1),
        "{:?}",
        sim.asserted_vectors()
    );
}

#[test]
fn rx_mode_programs_filters() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    let mc = [[0x01, 0x00, 0x5e, 0x00, 0x00, 0x01]];
    let uc = [[0x02, 0, 0, 0, 0, 1], [0x02, 0, 0, 0, 0, 2]];
    configure_mode(
        &sim,
        &mut ctrl,
        &mut tx,
        &mut rx,
        &bufs,
        RxMode {
            multicast: &mc,
            unicast: &uc,
            vlan_strip: true,
            ..RxMode::default()
        },
    );
    // The multicast hash bit is set in the MTA.
    let h = igb::mac::mc_hash(&mc[0], 0);
    let word = reg(&sim, regs::mta((h >> 5) as usize).offset);
    assert_ne!(word & (1 << (h & 31)), 0);
    // Secondary unicast addresses in RAR[1], RAR[2] with AV.
    for (i, a) in uc.iter().enumerate() {
        let (lo, _) = igb::mac::rar_words(a);
        assert_eq!(reg(&sim, regs::ral(i + 1).offset), lo);
        assert!(regs::Rah(reg(&sim, regs::rah(i + 1).offset)).is_set(regs::Rah::AV));
    }
    assert_eq!(reg(&sim, regs::ral(3).offset), 0);
    assert!(Ctrl(reg(&sim, regs::CTRL.offset)).is_set(Ctrl::VME));
    assert!(Vmolr(reg(&sim, regs::vmolr(0).offset)).is_set(Vmolr::STRVLAN));
    assert!(Vmolr(reg(&sim, regs::vmolr(0).offset)).is_set(Vmolr::ROMPE));
    // Promiscuous: UPE|MPE, VLAN filter off.
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            promiscuous: true,
            ..RxMode::default()
        },
    )
    .unwrap();
    let rctl = Rctl(reg(&sim, regs::RCTL.offset));
    assert!(rctl.is_set(Rctl::UPE) && rctl.is_set(Rctl::MPE) && !rctl.is_set(Rctl::VFE));
    assert!(rctl.is_set(Rctl::EN), "the rest of RCTL is kept");
    // Too many secondary addresses: unicast promiscuous.
    let many = [[0x02, 0, 0, 0, 1, 0]; 24];
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            unicast: &many,
            ..RxMode::default()
        },
    )
    .unwrap();
    let rctl = Rctl(reg(&sim, regs::RCTL.offset));
    assert!(rctl.is_set(Rctl::UPE) && !rctl.is_set(Rctl::MPE));
}

#[test]
fn vlan_filter_table_is_set_and_cleared() {
    let (sim, ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    ctrl.set_vlan_filter(&sim, 100, true);
    let (i, bit) = igb::mac::vfta_index(100);
    assert_eq!(reg(&sim, regs::vfta(i).offset), bit);
    ctrl.set_vlan_filter(&sim, 101, true);
    ctrl.set_vlan_filter(&sim, 100, false);
    assert_eq!(reg(&sim, regs::vfta(i).offset), 1 << (101 % 32));
}

#[test]
fn down_quiesces_and_reset_configure_up_recovers() {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    sim.run(ctrl.down(&sim));
    assert_eq!(ctrl.state(), State::Down);
    assert!(!Rctl(reg(&sim, regs::RCTL.offset)).is_set(Rctl::EN));
    assert!(!Tctl(reg(&sim, regs::TCTL.offset)).is_set(Tctl::EN));
    assert_eq!(reg(&sim, regs::IAM.offset), 0);
    assert!(!ctrl.link().up);
    // igb_down() then igb_reset(); igb_up() reconfigures.
    sim.run(ctrl.reset(&sim)).unwrap();
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert!(matches!(ev, LinkEvent::Up { .. }));
    let f = test_frame(128);
    match inject(&sim, &mut rx, &f) {
        Some(igb::rx::Rx::Frame(fr)) => assert_eq!(usize::from(fr.len), f.len()),
        other => panic!("{other:?}"),
    }
}

#[test]
fn phy_registers_are_reachable_through_the_controller() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let id1 = sim.run(ctrl.read_phy(&sim, 2)).unwrap();
    assert_eq!(u32::from(id1), phy_id::IGP03E1000_E >> 16);
    // A paged register (IGP port config, 0x10 on page 0 via register 31).
    sim.run(ctrl.write_phy(&sim, 0x19, 0x1234)).unwrap();
    assert_eq!(sim.run(ctrl.read_phy(&sim, 0x19)).unwrap(), 0x1234);
    // The SW_FW_SYNC PHY0 bit is released after each access.
    assert_eq!(reg(&sim, regs::SW_FW_SYNC.offset) & 0x2, 0);
    let mut w = [0u16; 3];
    sim.run(ctrl.read_nvm(&sim, 0, &mut w)).unwrap();
    assert_eq!(w[0].to_le_bytes(), [MAC[0], MAC[1]]);
}

#[test]
fn power_down_and_up_the_link() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    sim.run(ctrl.power_down_link(&sim)).unwrap();
    let bmcr = sim.with_device(|m, _| m.phy_reg(0, 0));
    assert_ne!(bmcr & 0x0800, 0, "BMCR.PDOWN");
    sim.run(ctrl.power_up_link(&sim)).unwrap();
    let bmcr = sim.with_device(|m, _| m.phy_reg(0, 0));
    assert_eq!(bmcr & 0x0800, 0);
}

#[test]
fn set_mac_addr_rewrites_rar0() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let new = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
    ctrl.set_mac_addr(&sim, new).unwrap();
    let (lo, _) = igb::mac::rar_words(&new);
    assert_eq!(reg(&sim, regs::ral(0).offset), lo);
    assert_eq!(ctrl.mac().perm_addr, MAC);
    // The NVM still has the permanent address.
    assert_eq!(sim.run(ctrl.read_mac_addr_from_nvm(&sim)).unwrap(), MAC);
}

#[test]
fn init_pci_sets_the_completion_timeout_range() {
    let (sim, ctrl) = world(ModelConfig::default());
    let pci = pci_config(&ModelConfig::default());
    let cap = hw::PciConfig::find_capability(&pci, 0x10).expect("PCIe capability");
    let before = hw::PciConfig::read16(&pci, cap.at(0x28));
    ctrl.init_pci(&pci);
    let after = hw::PciConfig::read16(&pci, cap.at(0x28));
    assert_eq!(after, before | 0x5);
    drop(sim);
}

#[test]
fn forced_speed_turns_flow_control_off() {
    let mut c = config();
    c.autoneg = false;
    c.forced_speed_duplex = igb::phy::adv::ADVERTISE_100_FULL;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), c);
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.mac().fc.current, FcMode::None);
    let ctrl_reg = Ctrl(reg(&sim, regs::CTRL.offset));
    assert!(ctrl_reg.is_set(Ctrl::FRCSPD) && ctrl_reg.is_set(Ctrl::FRCDPX));
    assert!(!ctrl_reg.is_set(Ctrl::RFCE) && !ctrl_reg.is_set(Ctrl::TFCE));
}

#[test]
fn watchdog_returns_its_next_deadline() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    let t = ctrl.timeouts().watchdog;
    let (ev, next) = sim.run(ctrl.watchdog(&sim)).unwrap();
    assert_eq!(ev, LinkEvent::NoChange);
    assert_eq!(next, sim.now().saturating_add(t));
    // A link interrupt asks for the watchdog now.
    sim.with_device(|m, _| m.set_link(false));
    sim.tick();
    assert!(ctrl.on_irq(irq(&ctrl).take_irq()));
}

#[test]
fn gigabit_link_up_waits_for_the_partner_without_sleeping() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(igb_model::Fault::RemoteRxNotReady));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let bound = ctrl.timeouts().remote_rx;
    // Autoneg completes; the first look that sees link waits for the
    // partner's receiver by returning a deadline one poll away.
    let mut waited = None;
    for _ in 0..200 {
        let t0 = sim.now();
        let (ev, next) = sim.run(ctrl.watchdog(&sim)).unwrap();
        assert_eq!(sim.now(), t0, "the watchdog never sleeps");
        if let LinkEvent::Up { .. } = ev {
            break;
        }
        if next == t0.saturating_add(bound.poll) {
            waited.get_or_insert(t0);
        }
        sim.advance(next.since(t0));
        ctrl.on_irq(irq(&ctrl).take_irq());
    }
    let first = waited.expect("waited for the remote receiver");
    // Linux gives up after 2 s ("exceed max 2 second") and reports the link.
    assert!(sim.now().since(first) >= bound.limit);
    assert!(ctrl.link().up);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, s)| s.contains("exceed max 2 second"))
    );
}

#[test]
fn control_futures_are_send() {
    use hw::dma::HostDma;
    use hw::testing::assert_send;
    // A stateless register block (ArrayMmio's cells are not `Sync`): every
    // read is zero, which `new` accepts.
    #[derive(Clone, Copy)]
    struct Bar0;
    impl hw::Mmio for Bar0 {
        fn read32(&self, _: usize) -> u32 {
            0
        }
        fn write32(&self, _: usize, _: u32) {}
        fn read16(&self, _: usize) -> u16 {
            0
        }
        fn write16(&self, _: usize, _: u16) {}
        fn read8(&self, _: usize) -> u8 {
            0
        }
        fn write8(&self, _: usize, _: u8) {}
    }
    let hal = hw::NopHal::<Bar0, HostDma<Vec<u8>>>::new();
    let mut ctrl = igb::Controller::new(Bar0, config()).unwrap();
    assert_send(&ctrl.reset(&hal));
    assert_send(&ctrl.watchdog(&hal));
    assert_send(&ctrl.validate_nvm_checksum(&hal));
    let reset = size_of_val(&ctrl.reset(&hal));
    let watchdog = size_of_val(&ctrl.watchdog(&hal));
    let read_mac = size_of_val(&ctrl.read_mac_addr(&hal));
    let sizes = [reset, watchdog, read_mac];
    println!("future sizes (reset, watchdog, read_mac_addr): {sizes:?}");
}
