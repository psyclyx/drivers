//! Probe, reset, link (2.5G autoneg, forced speed, flow control, the I225
//! debounce), interrupts, EEE/LTR, filters, NVM writes and shutdown against
//! the I225 model.

mod common;

use common::*;
use hw::PciConfig;
use igc::ctrl::{Config, Controller, LinkEvent, RxMode, State};
use igc::eee::{LTR_SCALE_1024, ltr_values};
use igc::irq::IntMode;
use igc::mac::{Duplex, FcMode, FilterType, Speed};
use igc::phy::{ForcedSpeedDuplex, advertise, reg as pr};
use igc::quirks::{Family, Quirks, dev_id};
use igc::regs::{self, Ctrl, CtrlExt, Eeer, Gpie, Icr, Ipcnfg, Rah, Rctl, Tctl, Txdctl, val};
use igc::{Error, PciId, PciKey};
use igc_model::{L1SS_OFFSET, Mbps, ModelConfig, Partner, pci_config};

#[test]
fn attach_only_reads() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    assert_eq!(ctrl.nvm().word_size, 4096);
    assert!(ctrl.nvm().flash);
    let writes = probe::query::count(&sim.records(), |r| {
        r.io().is_some_and(probe::record::Io::is_write)
    });
    assert_eq!(writes, 0, "Controller::new must not write registers");
}

#[test]
fn ids_and_config_space() {
    assert!(Config::for_pci(PciKey::new(PciId::new(0x8086, 0x10C9))).is_none());
    let cfg = ModelConfig {
        device_id: dev_id::I226_V,
        ..ModelConfig::default()
    };
    let pci = pci_config(&cfg);
    let c = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    assert_eq!(c.board.family, Family::I226);
    let (_sim, ctrl) = world(cfg);
    // I226: "Disable ASPM L1.2 on I226 devices to avoid packet loss".
    assert!(ctrl.init_pci(&pci));
    assert_eq!(pci.read32(L1SS_OFFSET + 8), 0xA, "L1.1 stays, L1.2 off");
    assert!(!ctrl.init_pci(&pci), "idempotent");
    // I225: nothing to do; I225-V carries the PTM erratum.
    let cfg = ModelConfig {
        device_id: dev_id::I225_V,
        ..ModelConfig::default()
    };
    let pci = pci_config(&cfg);
    let (_sim, ctrl) = world(cfg);
    assert!(!ctrl.init_pci(&pci));
    assert_eq!(pci.read32(L1SS_OFFSET + 8), 0xF);
    assert!(ctrl.quirks().contains(Quirks::NO_PTM_CROSSTSTAMP));
}

#[test]
fn probe_follows_igc_probe() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let resets_before = sim.with_device(|m, _| m.phy_resets());
    let mac = bring_up(&sim, &mut ctrl);
    assert_eq!(mac, MAC);
    assert_eq!(ctrl.state(), State::Reset);
    assert_eq!(ctrl.phy().id, igc_model::PHY_ID);
    assert_eq!(ctrl.phy().revision, 3);
    assert!(
        sim.with_device(|m, _| m.phy_resets()) > resets_before,
        "PHY reset first"
    );
    let t = sim.trace();
    let master = find_write(&t, regs::CTRL.offset, |v| v & 0x4 != 0).unwrap();
    let rctl0 = find_write(&t, regs::RCTL.offset, |v| v == 0).unwrap();
    let rst = find_write(&t, regs::CTRL.offset, |v| Ctrl(v as u32).is_set(Ctrl::RST)).unwrap();
    let rxpbs = find_write(&t, regs::RXPBS.offset, |v| {
        v as u32 == val::RXPBSIZE_EXP_BMC_DEFAULT
    })
    .unwrap();
    let vet = find_write(&t, regs::VET.offset, |v| v == 0x8100).unwrap();
    assert!(
        master < rctl0 && rctl0 < rst && rst < rxpbs && rxpbs < vet,
        "igc_reset_hw_base order"
    );
    assert_eq!(reg(&sim, regs::TXPBS.offset), val::TXPBSIZE_DEFAULT);
    assert!(CtrlExt(reg(&sim, regs::CTRL_EXT.offset)).is_set(CtrlExt::DRV_LOAD));
    // "Disable EEE for internal PHY devices": the hardware came up with it on.
    assert_eq!(reg(&sim, regs::IPCNFG.offset) & 0x1C, 0);
    assert_eq!(reg(&sim, regs::EEER.offset) & 0x7_0000, 0);
    // The interface is not running: the PHY is powered down.
    assert_ne!(
        sim.with_device(|m, _| m.phy_reg(0)) & eth::mii::BMCR_PDOWN,
        0
    );
    // TSN back to idle defaults.
    assert_eq!(reg(&sim, regs::TXARB.offset) & 0xFF, val::TXARB_DEFAULT);
    assert_eq!(reg(&sim, regs::QBVCYCLET.offset), val::NSEC_PER_SEC);
    assert_eq!(reg(&sim, regs::endqt(3).offset), val::NSEC_PER_SEC);
    // Flow control defaults: full, thresholds for the 34 KiB buffer.
    assert_eq!(ctrl.mac().fc.requested, Some(FcMode::Full));
    assert_eq!(
        (ctrl.mac().fc.high_water, ctrl.mac().fc.low_water),
        (23552, 23536)
    );
    assert!(sim.logs().iter().any(|(_, m)| m.contains("PHY")));
}

#[test]
fn probe_mac_address_sources() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let platform = [0x02, 0, 0, 0, 0, 7];
    assert_eq!(
        sim.run(ctrl.identify(&sim, Some(platform))).unwrap(),
        platform
    );
    assert_eq!(ctrl.mac().addr, platform);
    // A blank NVM gives an invalid address: the probe refuses it.
    let cfg = ModelConfig {
        mac: [0xFF; 6],
        device_id: dev_id::I225_BLANK_NVM,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    assert!(ctrl.quirks().contains(Quirks::BLANK_NVM));
    assert_eq!(
        sim.run(ctrl.identify(&sim, None)),
        Err(Error::Device(igc::Fault::MacAddress(eth::MacAddr(
            [0xFF; 6]
        ))))
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(sim.run(ctrl.identify(&sim, Some(platform))), Ok(platform));
}

#[test]
fn link_comes_up_at_2500_with_full_flow_control() {
    let (sim, ctrl, ..) = live(ModelConfig::default());
    assert_eq!(
        ctrl.link(),
        igc::LinkState {
            up: true,
            speed: Some(Speed::M2500),
            duplex: Some(Duplex::Full)
        }
    );
    // igc_phy_setup_autoneg(): everything in 0xAF, pause+asym, 2.5G in 7.32.
    sim.with_device(|m, _| {
        assert_eq!(m.phy_reg(4) & 0x0DE0, 0x0DE0);
        assert_eq!(m.phy_reg(9) & 0x0300, 0x0200);
        assert_eq!(m.phy_mmd(7, 0x20) & 0x80, 0x80);
    });
    let c = Ctrl(reg(&sim, regs::CTRL.offset));
    assert!(c.is_set(Ctrl::TFCE) && c.is_set(Ctrl::RFCE) && c.is_set(Ctrl::SLU));
    assert_eq!(ctrl.mac().fc.current, FcMode::Full);
    assert_eq!(reg(&sim, regs::FCRTH.offset), 23552);
    assert_eq!(
        reg(&sim, regs::FCRTL.offset),
        0x5BF0 | intel_eth::fc::FCRTL_XONE
    );
    assert_eq!(reg(&sim, regs::FCT.offset), val::FLOW_CONTROL_TYPE);
    assert_eq!(Tctl(reg(&sim, regs::TCTL.offset)).get(Tctl::COLD), 63);
    // LTR for 2.5 Gb/s and the 34 KiB buffer, EEE off.
    let v = ltr_values(2500, 34, 0);
    assert_eq!(reg(&sim, regs::LTRMINV.offset), v.minv());
    assert_eq!(reg(&sim, regs::LTRMAXV.offset), v.maxv());
    assert_eq!(v.min_scale, LTR_SCALE_1024);
    assert_eq!(ctrl.tx_timeout_factor(), 1);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m == "NIC Link is Up 2500 Mbps Full Duplex, Flow Control: RX/TX")
    );
}

#[test]
fn partner_speed_and_advertisement_limit_the_link() {
    let gig = ModelConfig {
        partner: Partner {
            max: Mbps::M1000,
            pause: false,
            asm_dir: false,
            ..Partner::default()
        },
        ..ModelConfig::default()
    };
    let (sim, ctrl, ..) = live(gig);
    assert_eq!(ctrl.link().speed, Some(Speed::M1000));
    // A partner that advertises no pause: Linux still takes Rx pause.
    assert_eq!(ctrl.mac().fc.current, FcMode::RxPause);
    let c = Ctrl(reg(&sim, regs::CTRL.offset));
    assert!(c.is_set(Ctrl::RFCE) && !c.is_set(Ctrl::TFCE));
    // Only 100 full advertised.
    let mut cfg = config(&ModelConfig::default());
    cfg.autoneg_advertised = advertise::FULL_100;
    let (sim, ctrl, ..) = live_with(ModelConfig::default(), cfg);
    assert_eq!(ctrl.link().speed, Some(Speed::M100));
    sim.with_device(|m, _| {
        assert_eq!(m.phy_mmd(7, 0x20) & 0x80, 0, "2.5G cleared");
        assert_eq!(m.phy_reg(9) & 0x0200, 0, "1000 cleared");
    });
    // Half duplex partner at 100: flow control off.
    let half = ModelConfig {
        partner: Partner {
            max: Mbps::M100,
            full_duplex: false,
            ..Partner::default()
        },
        ..ModelConfig::default()
    };
    let (_, ctrl, ..) = live(half);
    assert_eq!(ctrl.link().duplex, Some(Duplex::Half));
    assert_eq!(ctrl.mac().fc.current, FcMode::None);
}

#[test]
fn forced_speed_duplex() {
    let mut cfg = config(&ModelConfig::default());
    cfg.autoneg = false;
    cfg.forced_speed_duplex = ForcedSpeedDuplex::Full100;
    let (sim, ctrl, ..) = live_with(ModelConfig::default(), cfg);
    assert_eq!(ctrl.link().speed, Some(Speed::M100));
    let c = Ctrl(reg(&sim, regs::CTRL.offset));
    assert!(c.is_set(Ctrl::FRCSPD) && c.is_set(Ctrl::FRCDPX) && c.is_set(Ctrl::FD));
    assert_eq!(c.get(Ctrl::SPEED), Ctrl::SPEED_100);
    let bmcr = sim.with_device(|m, _| m.phy_reg(0));
    assert_eq!(
        bmcr & (eth::mii::BMCR_ANENABLE | eth::mii::BMCR_SPEED100 | eth::mii::BMCR_FULLDPLX),
        eth::mii::BMCR_SPEED100 | eth::mii::BMCR_FULLDPLX
    );
    cfg.forced_speed_duplex = ForcedSpeedDuplex::Half10;
    let (_, ctrl, ..) = live_with(ModelConfig::default(), cfg);
    assert_eq!(ctrl.link().speed, Some(Speed::M10));
    assert_eq!(ctrl.mac().fc.current, FcMode::None, "half duplex: no pause");
    assert_eq!(ctrl.tx_timeout_factor(), 14);
}

#[test]
fn link_down_up_and_the_i225_debounce() {
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    sim.with_device(|m, _| m.set_link(false));
    ctrl.on_irq(ctrl.irq_handle().take_irq());
    assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap().event, LinkEvent::Down);
    assert!(!ctrl.link().up);
    sim.with_device(|m, _| m.set_link(true));
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert!(matches!(
        ev,
        LinkEvent::Up {
            speed: Speed::M2500,
            ..
        }
    ));
    // A link-status change while the carrier is up: the I225 reports the
    // link down and keeps it down for a second (IGC_FLAG_NEED_LINK_UPDATE).
    sim.with_device(|m, _| m.set_link(false));
    sim.with_device(|m, _| m.set_link(true));
    sim.advance(ms(600));
    ctrl.on_irq(ctrl.irq_handle().take_irq());
    let t0 = sim.now();
    let w = sim.run(ctrl.watchdog(&sim)).unwrap();
    assert_eq!(w.event, LinkEvent::Down);
    assert_eq!(
        w.next,
        sim.now().saturating_add(ms(1000)),
        "debouncing: back in a second"
    );
    sim.advance(ms(500));
    assert_eq!(
        sim.run(ctrl.watchdog(&sim)).unwrap().event,
        LinkEvent::NoChange,
        "still debouncing"
    );
    sim.advance(ms(600));
    let w = sim.run(ctrl.watchdog(&sim)).unwrap();
    assert!(matches!(w.event, LinkEvent::Up { .. }));
    assert!(sim.now().since(t0) > core::time::Duration::from_secs(1));
    assert_eq!(w.next, sim.now().saturating_add(ms(2000)));
}

#[test]
fn msix_layout_and_vectors() {
    let mut cfg = config(&ModelConfig::default());
    cfg.int_mode = IntMode::MsiX;
    let (sim, ctrl, mut tx, ..) = live_with(ModelConfig::default(), cfg);
    let g = Gpie(reg(&sim, regs::GPIE.offset));
    assert!(
        g.is_set(Gpie::MSIX_MODE)
            && g.is_set(Gpie::EIAME)
            && g.is_set(Gpie::PBA)
            && g.is_set(Gpie::NSICR)
    );
    assert_eq!(reg(&sim, regs::IVAR_MISC.offset), 0x8000);
    assert_eq!(
        reg(&sim, regs::ivar(0).offset),
        0x8181,
        "rx0 and tx0 on vector 1"
    );
    assert_eq!(ctrl.eims_enable_mask(), 0b11);
    assert_eq!(reg(&sim, regs::EIMS.offset), 0b11);
    assert_eq!(reg(&sim, regs::EIAC.offset), 0b11);
    assert_eq!(
        Icr(reg(&sim, regs::IMS.offset)).0,
        Icr(0)
            .with(Icr::LSC, 1)
            .with(Icr::DOUTSYNC, 1)
            .with(Icr::DRSTA, 1)
            .0
    );
    assert_eq!(reg(&sim, regs::eitr(1).offset), 0x8000_0000 | 0x288);
    // Deliver what is pending (the link-change on vector 0) as the MSI-X
    // messages would, which auto-clears EICR per EIAC.
    sim.with_device(|m, _| {
        for v in sim::Device::asserted_vectors(m) {
            m.deliver_vector(v);
        }
    });
    let _ = transmit(&sim, &mut tx, &test_frame(60));
    sim.tick();
    assert_eq!(sim.asserted_vectors(), vec![1]);
}

#[test]
fn legacy_interrupts_and_shared_lines() {
    let (sim, mut ctrl, mut tx, ..) = live(ModelConfig::default());
    assert_eq!(
        Icr(reg(&sim, regs::IMS.offset)).0,
        Icr::ENABLE_MASK.with(Icr::DRSTA, 1).0
    );
    assert_eq!(reg(&sim, regs::IAM.offset), reg(&sim, regs::IMS.offset));
    let _ = transmit(&sim, &mut tx, &test_frame(60));
    sim.tick();
    assert!(sim.irq_asserted());
    let ev = ctrl.irq_handle().take_irq();
    ctrl.on_irq(ev);
    assert!(ev.asserted && ev.tx);
    assert!(!sim.irq_asserted(), "IAM masked the causes");
    ctrl.irq_handle().rearm_queue(1);
    // Nothing pending: "not ours".
    assert_eq!(ctrl.irq_handle().take_irq(), igc::Irq::default());
}

#[test]
fn eee_and_ltr() {
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    assert!(!sim.run(ctrl.eee_status(&sim)).unwrap().active);
    ctrl.set_eee(true).unwrap();
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.reset(&sim)).unwrap();
    let ip = Ipcnfg(reg(&sim, regs::IPCNFG.offset));
    assert!(
        ip.is_set(Ipcnfg::EEE_2_5G_AN)
            && ip.is_set(Ipcnfg::EEE_1G_AN)
            && ip.is_set(Ipcnfg::EEE_100M_AN)
    );
    assert!(Eeer(reg(&sim, regs::EEER.offset)).is_set(Eeer::TX_LPI_EN));
    sim.with_device(|m, _| m.set_reg(regs::EEE_SU.offset, 0x0000_1A22));
    sim.run(ctrl.power_up_link(&sim)).unwrap();
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert!(matches!(ev, LinkEvent::Up { .. }));
    let s = sim.run(ctrl.eee_status(&sim)).unwrap();
    assert!(s.enabled && s.active && s.tx_lpi_enabled && s.lp_2500 && s.lp_1000);
    // EEE on: LTRC.EEEMS_EN and tw_system in LTRMAXV.
    assert_ne!(reg(&sim, regs::LTRC.offset) & val::LTRC_EEEMS_EN, 0);
    let v = ltr_values(2500, 34, 0x22 * 500);
    assert_eq!(reg(&sim, regs::LTRMAXV.offset), v.maxv());
    // A half-duplex link turns EEE off.
    let half = ModelConfig {
        partner: Partner {
            max: Mbps::M100,
            full_duplex: false,
            ..Partner::default()
        },
        ..ModelConfig::default()
    };
    let mut cfg = config(&ModelConfig::default());
    cfg.eee = true;
    let (sim, mut ctrl) = world_with(half, cfg);
    bring_up(&sim, &mut ctrl);
    ctrl.set_eee(true).unwrap();
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &[]);
    let _ = wait_link(&sim, &mut ctrl).unwrap();
    assert!(!ctrl.eee_enabled());
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m.contains("EEE Disabled: unsupported at half duplex"))
    );
    assert!(ctrl.set_eee(true).is_err());
}

#[test]
fn rings_and_receive_control() {
    let (sim, ctrl, tx, rx, _bufs) = live(ModelConfig::default());
    assert_eq!(reg(&sim, regs::tdlen(0).offset), RING * 16);
    assert_eq!(
        u64::from(reg(&sim, regs::tdbal(0).offset)),
        tx.bus_addr().0 & 0xFFFF_FFFF
    );
    assert_eq!(reg(&sim, regs::rdlen(0).offset), RING * 16);
    assert_eq!(
        u64::from(reg(&sim, regs::rdbal(0).offset)),
        rx.bus_addr().0 & 0xFFFF_FFFF
    );
    assert_eq!(reg(&sim, regs::txdctl(0).offset), 0x0210_0108);
    assert_eq!(reg(&sim, regs::rxdctl(0).offset), 0x0204_0808);
    assert_eq!(reg(&sim, regs::srrctl(0).offset), 0x0200_0402);
    let r = Rctl(reg(&sim, regs::RCTL.offset));
    assert!(
        r.is_set(Rctl::EN) && r.is_set(Rctl::BAM) && r.is_set(Rctl::SECRC) && r.is_set(Rctl::LPE)
    );
    assert!(!r.is_set(Rctl::UPE) && !r.is_set(Rctl::SBP));
    let t = Tctl(reg(&sim, regs::TCTL.offset));
    assert!(t.is_set(Tctl::EN) && t.is_set(Tctl::PSP) && t.is_set(Tctl::RTLC));
    assert_eq!(t.get(Tctl::CT), 15);
    assert_eq!(reg(&sim, regs::RLPML.offset), 1648);
    assert_eq!(reg(&sim, regs::MRQC.offset), 0x0037_0002);
    assert_eq!(reg(&sim, regs::RXCSUM.offset) & 0x2800, 0x2800);
    assert_ne!(
        reg(&sim, regs::RFCTL.offset) & val::RFCTL_IPV6_EX_DIS,
        0,
        "IPv6 options erratum"
    );
    assert!(Ctrl(reg(&sim, regs::CTRL.offset)).is_set(Ctrl::VME));
    assert_eq!(ctrl.state(), State::Up);
    assert_eq!(reg(&sim, regs::rdt(0).offset), RING - 1);
}

#[test]
fn filters_mac_address_and_modes() {
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    let extra = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
    let mcast = [0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB];
    ctrl.set_rx_mode(RxMode {
        unicast: &[extra],
        multicast: &[mcast],
        ..RxMode::default()
    });
    let i = (0..16)
        .find(|&i| reg(&sim, regs::ral(i).offset) == 0x3322_1102)
        .unwrap();
    assert!(i > 0);
    assert!(Rah(reg(&sim, regs::rah(i).offset)).is_set(Rah::AV));
    let (word, bit) =
        intel_eth::filters::mta_position(intel_eth::filters::mc_hash(&mcast, 0, 128), 128);
    assert_eq!(reg(&sim, regs::mta(word).offset), bit);
    // Fill every slot: unicast promiscuous.
    let many: Vec<[u8; 6]> = (0..20u8).map(|n| [0x02, 0, 0, 0, 1, n]).collect();
    ctrl.set_rx_mode(RxMode {
        unicast: &many,
        ..RxMode::default()
    });
    assert!(Rctl(reg(&sim, regs::RCTL.offset)).is_set(Rctl::UPE));
    ctrl.del_mac_filter(FilterType::Dst, &extra);
    assert!(!(0..16).any(|i| reg(&sim, regs::ral(i).offset) == 0x3322_1102));
    ctrl.set_rx_mode(RxMode {
        promiscuous: true,
        ..RxMode::default()
    });
    let r = Rctl(reg(&sim, regs::RCTL.offset));
    assert!(r.is_set(Rctl::UPE) && r.is_set(Rctl::MPE));
    // Steering a source address to queue 2.
    let idx = ctrl
        .add_mac_filter(FilterType::Src, &PEER, Some(2))
        .unwrap();
    let h = Rah(reg(&sim, regs::rah(idx).offset));
    assert_eq!(
        (
            h.get(Rah::ASEL),
            h.get(Rah::QSEL),
            h.is_set(Rah::QSEL_ENABLE)
        ),
        (1, 2, true)
    );
    // New station address.
    let new = [0x02, 0xAA, 0, 0, 0, 1];
    ctrl.set_mac_addr(new).unwrap();
    assert_eq!(reg(&sim, regs::ral(0).offset), 0x0000_AA02);
    assert!(ctrl.set_mac_addr([1, 0, 0, 0, 0, 0]).is_err());
}

#[test]
fn down_reset_and_restart() {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    sim.run(ctrl.down(&sim));
    assert_eq!(ctrl.state(), State::Down);
    assert!(!Rctl(reg(&sim, regs::RCTL.offset)).is_set(Rctl::EN));
    assert_eq!(reg(&sim, regs::IMS.offset), 0);
    assert!(!ctrl.link().up);
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.disable_tx_ring_hw(0);
    let t = Txdctl(reg(&sim, regs::txdctl(0).offset));
    assert!(t.is_set(Txdctl::SWFLUSH) && !t.is_set(Txdctl::QUEUE_ENABLE));
    tx.reset();
    rx.reset();
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert!(matches!(
        wait_link(&sim, &mut ctrl).unwrap(),
        LinkEvent::Up { .. }
    ));
    let f = test_frame(100);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    sim.tick();
    assert!(tx.reclaim(&sim, &h));
    ctrl.release_hw_control();
    assert!(!CtrlExt(reg(&sim, regs::CTRL_EXT.offset)).is_set(CtrlExt::DRV_LOAD));
}

#[test]
fn nvm_write_and_flash_commit() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.write_nvm(&sim, 0x30, &[0xBEEF, 0x1234]))
        .unwrap();
    let mut w = [0u16; 2];
    sim.run(ctrl.read_nvm(&sim, 0x30, &mut w)).unwrap();
    assert_eq!(w, [0xBEEF, 0x1234]);
    assert!(
        sim.run(ctrl.validate_nvm_checksum(&sim)).is_err(),
        "checksum stale"
    );
    sim.run(ctrl.update_nvm_checksum(&sim)).unwrap();
    sim.run(ctrl.validate_nvm_checksum(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.flash_commits, 1);
        assert_eq!(m.flash_image()[0x30], 0xBEEF);
    });
    // Out of bounds.
    let mut big = [0u16; 2];
    assert!(matches!(
        sim.run(ctrl.read_nvm(&sim, 4095, &mut big)),
        Err(Error::Invalid(igc::Invalid::NvmRange { .. }))
    ));
    // Semaphores released after every access.
    assert_eq!(reg(&sim, regs::SW_FW_SYNC.offset) & 0xFFFF, 0);
    assert_eq!(reg(&sim, regs::SWSM.offset) & 3, 0);
}

#[test]
fn rx_fifo_flush_with_manageability() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.set_reg(
            regs::MANC.offset,
            regs::Manc(0).with(regs::Manc::RCV_TCO_EN, 1).0,
        );
    });
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    sim.clear_trace();
    sim.run(ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default()))
        .unwrap();
    let t = sim.trace();
    assert!(
        count_writes(&t, regs::RLPML.offset) >= 3,
        "RLPML zeroed and restored"
    );
    let w = writes(&t, regs::RCTL.offset);
    assert!(
        w.iter()
            .any(|(_, v)| *v as u32 & 0x2 == 0 && *v as u32 & 0x20 != 0),
        "temp RCTL without EN, with LPE"
    );
    assert!(Rctl(reg(&sim, regs::RCTL.offset)).is_set(Rctl::EN));
    assert_ne!(
        reg(&sim, regs::rxdctl(0).offset) & (1 << 25),
        0,
        "queue restored"
    );
}

#[test]
fn phy_access_and_power() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    assert_eq!(
        sim.run(ctrl.phy_fw_version(&sim)).unwrap(),
        igc_model::GPHY_VERSION
    );
    assert_eq!(
        sim.run(ctrl.read_phy(&sim, pr::mmd(7, 0x3C))).unwrap(),
        0x0006
    );
    sim.run(ctrl.write_phy(&sim, pr::mmd(7, 0x3C), 0x0004))
        .unwrap();
    assert_eq!(sim.with_device(|m, _| m.phy_mmd(7, 0x3C)), 0x0004);
    assert!(matches!(
        sim.run(ctrl.read_phy(&sim, 40)),
        Err(Error::Invalid(igc::Invalid::PhyRegister(40)))
    ));
    sim.run(ctrl.power_up_link(&sim)).unwrap();
    assert_eq!(
        sim.with_device(|m, _| m.phy_reg(0)) & eth::mii::BMCR_PDOWN,
        0
    );
    sim.run(ctrl.power_down_link(&sim)).unwrap();
    assert_ne!(
        sim.with_device(|m, _| m.phy_reg(0)) & eth::mii::BMCR_PDOWN,
        0
    );
}

#[test]
fn shortened_timeouts_and_i226() {
    let mut cfg = config(&ModelConfig {
        device_id: dev_id::I226_LM,
        ..ModelConfig::default()
    });
    cfg.timeouts.swfw_sync = hw::Bound::new(ms(20), ms(5));
    let model = ModelConfig {
        device_id: dev_id::I226_LM,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_with(model, cfg);
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.board().family, Family::I226);
    // igc_tsn_restore_retx_default() runs on I226 only.
    assert!(count_writes(&sim.trace(), regs::RETX_CTL.offset) > 0);
    let (sim225, mut c225) = world(ModelConfig::default());
    bring_up(&sim225, &mut c225);
    assert_eq!(count_writes(&sim225.trace(), regs::RETX_CTL.offset), 0);
    sim.with_device(|m, _| m.inject(igc_model::Fault::FirmwareHoldsSwFwSync));
    let t0 = sim.now();
    assert!(sim.run(ctrl.read_phy(&sim, 2)).is_err());
    assert!(sim.now().since(t0) < ms(100));
    let c = Controller::new(sim.mmio(), Config { mtu: 10, ..cfg });
    assert!(c.is_err());
}
