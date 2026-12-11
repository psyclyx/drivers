//! Attach, reset, MAC address, `up`, link, filters, coalescing, counters
//! and `down` against the model, for each modelled chip.

mod common;

use common::*;
use pure_hw::Mmio;
use pure_hw::PciConfig;
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, NopHal};
use pure_r8169::ctrl::{Config, Controller, Features, LinkEvent, State};
use pure_r8169::fw::Firmware;
use pure_r8169::irq::Coalesce;
use pure_r8169::mac::{RxMode, Speed};
use pure_r8169::quirks::firmware;
use pure_r8169::regs::{self, ChipCmd, cpcmd, rxcfg};
use pure_r8169::{Error, Invalid, MacVersion, PciId};
use pure_r8169_model::Chip;
use pure_sim::{Access, Width};

const CHIPS: [Chip; 3] = [Chip::Rtl8168h, Chip::Rtl8125b, Chip::Rtl8169sc];

#[test]
fn attach_identifies_and_only_reads() {
    for (chip, ver) in [
        (Chip::Rtl8168h, MacVersion::V46),
        (Chip::Rtl8125b, MacVersion::V63),
        (Chip::Rtl8169sc, MacVersion::V05),
    ] {
        let (sim, ctrl, _pci) = world(model(chip));
        assert_eq!(ctrl.mac_version(), ver);
        assert_eq!(ctrl.xid(), (chip.xid(), false));
        assert_eq!(ctrl.state(), State::New);
        let writes = sim
            .trace()
            .iter()
            .filter(|a| matches!(a, Access::Write { .. }))
            .count();
        assert_eq!(writes, 0, "{chip:?}: Controller::new must not write");
    }
    let (_, ctrl, _) = world(model(Chip::Rtl8168h));
    assert_eq!(ctrl.chip().name, "RTL8168h/8111h");
    assert_eq!(ctrl.chip().fw_name, Some(firmware::FIRMWARE_8168H_2));
}

#[test]
fn config_follows_the_pci_table() {
    let pci = pci_for(Chip::Rtl8168h);
    let c = Config::for_pci_config(&pci).unwrap();
    assert_eq!(c.pci_id, PciId::new(0x10ec, 0x8168));
    assert_eq!(c.revision, 0x15);
    assert!(c.gmii());
    assert!(matches!(
        Config::for_pci(PciId::new(0x8086, 0x10d3), None),
        Err(Error::Invalid(Invalid::UnknownDevice(_)))
    ));
    // The 8136 row is a 100 Mbit part: an 8168h MAC id becomes the 8107e.
    let mut c = Config::for_pci(PciId::new(0x10ec, 0x8136), None).unwrap();
    assert!(!c.gmii());
    let (_, ctrl) = world_with(model(Chip::Rtl8168h), &c);
    assert_eq!(ctrl.mac_version(), MacVersion::V48);
    // A jumbo MTU beyond the chip's limit is refused at attach.
    c = Config::for_pci(PciId::new(0x10ec, 0x8168), None).unwrap();
    c.mtu = 9195;
    let sim = pure_sim::Sim::new(
        pure_r8169_model::R8169Model::new(model(Chip::Rtl8168h)),
        pure_sim::BusAddr(0),
    );
    assert!(Ctrl::new(sim.mmio(), c).is_err());
}

#[test]
fn unknown_chip_and_absent_device() {
    type H = NopHal<ArrayMmio<0x40>, HostDma<Vec<u8>>>;
    let cfg = Config::for_pci(PciId::new(0x10ec, 0x8168), None).unwrap();
    let m = ArrayMmio::<0x40>::new();
    Mmio::write32(&m, regs::TX_CONFIG.offset, 0x0010_0000);
    assert!(matches!(
        Controller::<H>::new(m, cfg),
        Err(Error::UnknownChip {
            xid: 0x001,
            extended: false
        })
    ));
    let m = ArrayMmio::<0x40>::new();
    Mmio::write32(&m, regs::TX_CONFIG.offset, u32::MAX);
    assert!(matches!(
        Controller::<H>::new(m, cfg),
        Err(Error::ControllerGone)
    ));
    // The extended-id marker sends the lookup to TX_CONFIG_V2, which an
    // ArrayMmio this small reads as zero: RTL9151AS.
    let m = ArrayMmio::<0x2000>::new();
    Mmio::write32(&m, regs::TX_CONFIG.offset, 0x7c8 << 20);
    let c = Controller::<NopHal<ArrayMmio<0x2000>, HostDma<Vec<u8>>>>::new(m, cfg).unwrap();
    assert_eq!(c.mac_version(), MacVersion::V64);
    assert_eq!(c.xid(), (0, true));
}

#[test]
fn reset_follows_rtl_init_one() {
    for chip in CHIPS {
        let (sim, mut ctrl, _pci) = world(model(chip));
        sim.run(ctrl.reset(&sim)).expect("reset");
        assert_eq!(ctrl.state(), State::Reset);
        let t = sim.trace();
        let rxcfg = find_write(&t, regs::RX_CONFIG.offset, |_| true).expect("rtl_init_rxcfg");
        let rst = find_write(&t, regs::CHIP_CMD.offset, |v| {
            ChipCmd(v as u8).is_set(ChipCmd::RESET)
        })
        .expect("CmdReset");
        assert!(rxcfg < rst, "{chip:?}: RxConfig before the reset");
        sim.with_device(|m, _| {
            assert_eq!(m.resets, 1);
            assert_eq!(m.imr(), 0, "interrupts masked");
            assert_eq!(m.reg(regs::CHIP_CMD.offset, Width::W8) & 0x10, 0);
        });
        for (_, line) in sim.logs() {
            assert!(line.starts_with("r8169: "), "{line}");
        }
    }
    // 8168g and later run rtl_hw_init_8168g(): RXDV gate, OOB off, e8de.
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8168h));
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.mac_ocp(0xe8de) & (1 << 15), 1 << 15);
        assert_ne!(
            m.reg(regs::MISC.offset, Width::W32) & (1 << 19),
            0,
            "RXDV_GATED_EN"
        );
    });
    // ... and rtl_hw_init_8125() on the 8125.
    let (sim, mut ctrl, _) = world(model(Chip::Rtl8125b));
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.mac_ocp(0xc0aa), 0x07d0);
        assert_eq!(m.mac_ocp(0xc01e), 0x5555);
    });
}

#[test]
fn mac_address_from_each_source() {
    for chip in CHIPS {
        let (sim, mut ctrl, _pci) = world(model(chip));
        let mac = bring_up(&sim, &mut ctrl);
        assert_eq!(mac, MAC, "{chip:?}");
        sim.with_device(|m, _| {
            assert_eq!(m.station_addr(), MAC);
            assert_eq!(m.locked_writes, 0, "MAC0 written with Cfg9346 unlocked");
        });
        // A new address lands in MAC0..5.
        let new = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
        sim.run(ctrl.set_mac_addr(&sim, new)).unwrap();
        sim.with_device(|m, _| assert_eq!(m.station_addr(), new));
        assert_eq!(
            sim.with_device(|m, _| m.reg(regs::CFG9346.offset, Width::W8)),
            u64::from(regs::cfg9346::LOCK),
            "relocked"
        );
    }
    // 8168h: from ERI 0xe0/0xe4, not MAC0.
    let (sim, ctrl, _) = world(model(Chip::Rtl8168h));
    sim.with_device(|m, _| {
        use pure_sim::Device;
        let mut bus = pure_sim::Bus::new(pure_sim::BusAddr(0));
        m.mmio_write(&mut bus, regs::CFG9346.offset, Width::W8, 0xc0);
        m.mmio_write(&mut bus, 0, Width::W32, 0);
    });
    assert_eq!(sim.run(ctrl.read_mac_addr(&sim)).unwrap(), Some(MAC));
    // 8169 with an invalid address: None, the caller picks one.
    let (sim, ctrl, _) = world(pure_r8169_model::ModelConfig {
        mac: [0; 6],
        ..model(Chip::Rtl8169sc)
    });
    assert_eq!(sim.run(ctrl.read_mac_addr(&sim)).unwrap(), None);
}

#[test]
fn up_programs_the_chip_like_rtl_hw_start() {
    for chip in CHIPS {
        let l = live(model(chip));
        let ver = l.ctrl.mac_version();
        assert_eq!(l.ctrl.state(), State::Up, "{chip:?}");
        let t = l.sim.trace();
        let read = |off, w| l.sim.with_device(|m, _| m.reg(off, w));
        // Ring addresses, high before low.
        let hi = find_write(&t, regs::TX_DESC_START_ADDR_HIGH.offset, |_| true).unwrap();
        let lo = find_write(&t, regs::TX_DESC_START_ADDR_LOW.offset, |_| true).unwrap();
        assert!(hi < lo, "{chip:?}: TxDescAddrHigh first");
        assert_eq!(
            read(regs::TX_DESC_START_ADDR_LOW.offset, Width::W32),
            l.tx.bus_addr().0 & 0xffff_ffff
        );
        assert_eq!(
            read(regs::RX_DESC_ADDR_LOW.offset, Width::W32),
            l.rx.bus_addr().0 & 0xffff_ffff
        );
        // Engines on, filter on, interrupts on.
        let cmd = ChipCmd(read(regs::CHIP_CMD.offset, Width::W8) as u8);
        assert!(cmd.is_set(ChipCmd::TX_ENB) && cmd.is_set(ChipCmd::RX_ENB));
        let rx_config = read(regs::RX_CONFIG.offset, Width::W32) as u32;
        assert_eq!(
            rx_config & rxcfg::ACCEPT_MASK,
            rxcfg::ACCEPT_BROADCAST | rxcfg::ACCEPT_MY_PHYS
        );
        assert_eq!(
            read(regs::TX_CONFIG.offset, Width::W32) as u32 & 0x0007_ffff & !regs::txcfg::EMPTY,
            pure_r8169::hw_start::tx_config_value(ver) & 0x0007_ffff
        );
        assert_eq!(l.sim.with_device(|m, _| m.imr()), l.ctrl.irq_mask().0);
        assert_eq!(read(regs::RX_MAX_SIZE.offset, Width::W16), 0x4000);
        assert_eq!(
            read(regs::CFG9346.offset, Width::W8),
            0,
            "locked at the end"
        );
        assert_eq!(l.sim.with_device(|m, _| m.locked_writes), 0, "{chip:?}");
        // Bus mastering on; max read request 4096 on a gigabit part.
        assert_ne!(l.pci.read16(pure_r8169::pcie::PCI_COMMAND) & 4, 0);
        let cap = pure_r8169::pcie::pcie_cap(&l.pci).unwrap();
        assert_eq!(l.pci.read16(cap + 8) & 0x7000, 5 << 12);
    }
    // 8168h: the version program and the PHY table ran.
    let l = live(model(Chip::Rtl8168h));
    l.sim.with_device(|m, _| {
        // rtl_hw_start_8168h_1(): e_info_8168h_1 row (0x05, 0xffff, 0x2089).
        assert_eq!(m.ephy(0x05), 0x2089);
        // rtl_set_fifo_size(tp, 0x08, 0x10, 0x02, 0x06).
        assert_eq!(m.eri(0xc8), 0x0008_0002);
        // rtl_set_eee_txidle_timer(): 1500 + 14 + 0x20.
        assert_eq!(m.mac_ocp(0xe048), 1546);
        // The PHY came out of soft reset with autoneg on.
        assert_eq!(m.phy_reg(0) & 0x9000, 0x1000);
    });
    assert_eq!(
        l.ctrl.cp_cmd() & (cpcmd::RX_CHK_SUM | cpcmd::RX_VLAN),
        cpcmd::RX_CHK_SUM | cpcmd::RX_VLAN
    );
    // 8169: rtl_hw_start_8169() and the PCI fixups of rtl8169_init_phy().
    let l = live(model(Chip::Rtl8169sc));
    assert_eq!(l.pci.read8(0x0d), 0x40, "PCI_LATENCY_TIMER");
    assert_eq!(l.pci.read8(0x0c), 0x08, "PCI_CACHE_LINE_SIZE");
    l.sim.with_device(|m, _| {
        assert_eq!(m.reg(regs::MAGIC_7C.offset, Width::W32), 0x000f_ff00);
        assert_eq!(m.reg(regs::EARLY_TX_THRES.offset, Width::W8), 0x3f);
        assert_ne!(
            m.reg(regs::CPLUS_CMD.offset, Width::W16) as u16 & cpcmd::PCI_MUL_RW,
            0
        );
    });
}

#[test]
fn link_up_down_and_interrupts() {
    let mut l = live(model(Chip::Rtl8168h));
    assert_eq!(l.ctrl.link().speed, Some(Speed::S1000));
    assert!(
        l.sim
            .logs()
            .iter()
            .any(|(_, s)| s.contains("Link is Up - 1000Mbps/Full"))
    );
    // Pull the cable: LinkChg, then Down.
    l.sim.with_device(|m, _| m.set_link(false));
    assert!(l.sim.irq_asserted());
    let ev = l.ctrl.handle_irq(&l.sim).unwrap();
    assert!(ev.ours && ev.link_change && !ev.rx && !ev.tx);
    assert!(!l.sim.irq_asserted(), "masked and acknowledged");
    assert_eq!(l.sim.with_device(|m, _| m.isr()), 0);
    assert_eq!(
        l.sim.run(l.ctrl.check_link(&l.sim)).unwrap(),
        LinkEvent::Down
    );
    l.ctrl.irq_enable(&l.sim);
    // Back: autoneg completes after the model's latency.
    l.sim.with_device(|m, _| m.set_link(true));
    assert_eq!(
        l.sim.run(l.ctrl.check_link(&l.sim)).unwrap(),
        LinkEvent::NoChange
    );
    let ev = wait_link(&l.sim, &mut l.ctrl).unwrap();
    assert_eq!(
        ev,
        LinkEvent::Up {
            speed: Some(Speed::S1000),
            full_duplex: true
        }
    );
    // A shared-line interrupt that is not ours is left alone.
    let _ = l.ctrl.handle_irq(&l.sim);
    l.ctrl.irq_enable(&l.sim);
    let ev = l.ctrl.handle_irq(&l.sim).unwrap();
    assert!(!ev.ours);
}

#[test]
fn receive_filter_and_multicast_hash() {
    for chip in CHIPS {
        let mut l = live(model(chip));
        let group = [0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb];
        let other = [0x01, 0x00, 0x5e, 0x00, 0x00, 0x02];
        let deliver = |l: &mut Live, dst: [u8; 6]| {
            let f = frame(dst, PEER, 0x88b5, &[0u8; 50]);
            let ok = l.sim.with_device(|m, bus| m.inject_frame(bus, &f));
            if ok {
                let r = l.rx.receive(&l.sim).unwrap();
                l.repost(&r);
            }
            ok
        };
        assert!(!deliver(&mut l, group), "{chip:?}: no multicast by default");
        assert!(deliver(&mut l, [0xff; 6]), "broadcast");
        assert!(!deliver(&mut l, PEER), "someone else's unicast");
        l.ctrl.set_rx_mode(
            &l.sim,
            RxMode {
                multicast: &[group],
                ..RxMode::default()
            },
        );
        assert!(
            deliver(&mut l, group),
            "{chip:?}: the hash the driver computed is the one the chip checks"
        );
        assert!(
            !deliver(&mut l, other),
            "{chip:?}: a group in another bucket"
        );
        l.ctrl.set_rx_mode(
            &l.sim,
            RxMode {
                promiscuous: true,
                ..RxMode::default()
            },
        );
        assert!(deliver(&mut l, PEER), "promiscuous");
    }
}

#[test]
fn coalescing_and_features() {
    let mut l = live(model(Chip::Rtl8168h));
    let c = Coalesce {
        tx_usecs: 50,
        tx_frames: 4,
        rx_usecs: 10,
        rx_frames: 8,
    };
    l.ctrl.set_coalesce(&l.sim, c).unwrap();
    assert_eq!(l.ctrl.coalesce(&l.sim), Some(c));
    let mut l8125 = live(model(Chip::Rtl8125b));
    assert!(matches!(
        l8125.ctrl.set_coalesce(&l8125.sim, c),
        Err(Error::Invalid(Invalid::NotOnThisChip))
    ));
    // RXALL: the accept-error bits; no RxChkSum.
    let f = Features {
        rx_all: true,
        rx_csum: false,
        ..Features::LINUX
    };
    l.ctrl.set_features(&l.sim, f);
    let rxc = l
        .sim
        .with_device(|m, _| m.reg(regs::RX_CONFIG.offset, Width::W32)) as u32;
    assert_eq!(rxc & rxcfg::ACCEPT_ERR_MASK, rxcfg::ACCEPT_ERR_MASK);
    assert_eq!(l.ctrl.cp_cmd() & cpcmd::RX_CHK_SUM, 0);
    assert!(l.ctrl.rx_options().rx_all);
    // 8125: VLAN stripping is an RxConfig bit.
    l8125.ctrl.set_features(
        &l8125.sim,
        Features {
            rx_vlan: false,
            ..Features::LINUX
        },
    );
    let rxc = l8125
        .sim
        .with_device(|m, _| m.reg(regs::RX_CONFIG.offset, Width::W32)) as u32;
    assert_eq!(rxc & rxcfg::RX_VLAN_8125, 0);
}

#[test]
fn tally_counters() {
    let mut l = live(model(Chip::Rtl8125b));
    let ctr = l.sim.alloc(256, 64);
    sim_reset_counters(&l, &ctr);
    for _ in 0..3 {
        let r = l.inject(&test_frame(100)).unwrap();
        l.repost(&r);
    }
    let c = l
        .sim
        .run(l.ctrl.dump_counters(&l.sim, &ctr))
        .unwrap()
        .unwrap();
    assert_eq!(c.rx_packets, 3);
    assert_eq!(c.rx_octets, 300);
    // Bad buffers are refused before anything is written.
    let small = l.sim.alloc(64, 64);
    assert!(matches!(
        l.sim.run(l.ctrl.dump_counters(&l.sim, &small)),
        Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    // VER_05 cannot reset its counters.
    let l = live(model(Chip::Rtl8169sc));
    let ctr = l.sim.alloc(256, 64);
    assert!(matches!(
        l.sim.run(l.ctrl.reset_counters(&l.sim, &ctr)),
        Err(Error::Unsupported(_))
    ));
}

fn sim_reset_counters(l: &Live, ctr: &Dma) {
    l.sim.run(l.ctrl.reset_counters(&l.sim, ctr)).unwrap();
}

#[test]
fn down_quiesces_and_resets() {
    for chip in CHIPS {
        let mut l = live(model(chip));
        l.sim.clear_trace();
        l.sim
            .run(l.ctrl.down(&l.sim, &l.pci, &mut l.tx))
            .expect("down");
        assert_eq!(l.ctrl.state(), State::Down);
        assert_eq!(
            l.pci.read16(pure_r8169::pcie::PCI_COMMAND) & 4,
            0,
            "bus master off"
        );
        l.sim.with_device(|m, _| {
            assert_eq!(m.imr(), 0);
            let cmd = ChipCmd(m.reg(regs::CHIP_CMD.offset, Width::W8) as u8);
            assert!(!cmd.is_set(ChipCmd::RX_ENB) && !cmd.is_set(ChipCmd::TX_ENB));
        });
        let t = l.sim.trace();
        assert!(
            find_write(&t, regs::CHIP_CMD.offset, |v| v & 0x10 != 0).is_some(),
            "rtl_hw_reset"
        );
        // And back up again.
        open(
            &l.sim,
            &mut l.ctrl,
            &l.pci,
            &mut l.tx,
            &mut l.rx,
            &l.bufs,
            None,
        )
        .expect("up again");
        assert_eq!(l.ctrl.state(), State::Up);
    }
}

#[test]
fn phy_firmware_is_applied_where_linux_applies_it() {
    use pure_r8169::fw::{Action, Opcode};
    let (sim, mut ctrl, pci) = world(model(Chip::Rtl8168h));
    bring_up(&sim, &mut ctrl);
    // Select page 0x0b82 and write 0x1234 to register 0x10 (GPHY OCP
    // 0xb820), then back to page 0.
    let w = |regno, data| {
        Action {
            opcode: Opcode::Write,
            regno,
            data,
        }
        .encode()
    };
    let blob = fw_blob(
        "rtl8168h-2_0.0.2 02/26/15",
        &[w(0x1f, 0x0b82), w(0x10, 0x1234), w(0x1f, 0)],
    );
    let fw = Firmware::parse(&blob, firmware::FIRMWARE_8168H_2).unwrap();
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize);
    open(&sim, &mut ctrl, &pci, &mut tx, &mut rx, &bufs, Some(&fw)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.phy_ocp(0xb820)), 0x1234);
}
