//! Attach, reset, MAC address, `up`, link, filters, coalescing, counters
//! and `down` against the model, for each modelled chip.

mod common;

use common::*;
use eth::Speed;
use hw::ArrayMmio;
use hw::Mmio;
use hw::PciConfig;
use hw::PciId;
use hw::pci::pcie::ExpCap;
use hw::pci::{PCI_COMMAND, PciKey};
use r8169::ctrl::{Config, Controller, Features, LinkEvent, State};
use r8169::fw::Firmware;
use r8169::irq::Coalesce;
use r8169::mac::RxMode;
use r8169::quirks::firmware;
use r8169::regs::{self, ChipCmd, cpcmd, rxcfg};
use r8169::{Error, Invalid, MacVersion, Unsupported};
use r8169_model::Chip;
use sim::Width;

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
        let writes = probe::query::count(&sim.trace(), |r| r.io().is_some_and(probe::Io::is_write));
        assert_eq!(writes, 0, "{chip:?}: Controller::new must not write");
    }
    let (_, ctrl, _) = world(model(Chip::Rtl8168h));
    assert_eq!(ctrl.chip_info().name, "RTL8168h/8111h");
    assert_eq!(ctrl.chip_info().fw_name, Some(firmware::FIRMWARE_8168H_2));
}

#[test]
fn config_follows_the_pci_table() {
    let pci = pci_for(Chip::Rtl8168h);
    let c = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    assert_eq!(c.key.id, PciId::new(0x10ec, 0x8168));
    assert_eq!(c.key.revision, 0x15);
    assert!(c.gmii());
    assert_eq!(
        Config::for_pci(PciKey::new(PciId::new(0x8086, 0x10d3))),
        None
    );
    // The 8136 row is a 100 Mbit part: an 8168h MAC id becomes the 8107e.
    let mut c = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8136))).unwrap();
    assert!(!c.gmii());
    let (_, ctrl) = world_with(model(Chip::Rtl8168h), c);
    assert_eq!(ctrl.mac_version(), MacVersion::V48);
    // A jumbo MTU beyond the chip's limit is refused at attach.
    c = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8168))).unwrap();
    c.mtu = 9195;
    let sim = sim::Sim::new(
        r8169_model::R8169Model::new(model(Chip::Rtl8168h)),
        sim::DMA_BASE,
    );
    assert!(Ctrl::new(sim.mmio(), c).is_err());
}

#[test]
fn unknown_chip_and_absent_device() {
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8168))).unwrap();
    let m = ArrayMmio::<0x40>::new();
    Mmio::write32(&m, regs::TX_CONFIG.offset, 0x0010_0000);
    assert!(matches!(
        Controller::new(m, cfg),
        Err(Error::Unsupported(Unsupported::Chip {
            xid: 0x001,
            extended: false
        }))
    ));
    let m = ArrayMmio::<0x40>::new();
    Mmio::write32(&m, regs::TX_CONFIG.offset, u32::MAX);
    assert!(matches!(Controller::new(m, cfg), Err(Error::Gone)));
    // The extended-id marker sends the lookup to TX_CONFIG_V2, which an
    // ArrayMmio this small reads as zero: RTL9151AS.
    let m = ArrayMmio::<0x2000>::new();
    Mmio::write32(&m, regs::TX_CONFIG.offset, 0x7c8 << 20);
    let c = Controller::new(m, cfg).unwrap();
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
        // The sink adds the device; messages carry no hand-typed prefix.
        for (_, line) in sim.logs() {
            assert!(!line.starts_with("r8169: "), "{line}");
        }
        assert!(
            sim.device_logs()
                .iter()
                .all(|(_, d, _)| *d == r8169::DEVICE)
        );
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
        use sim::Device;
        let mut bus = sim::Ctx::new(sim::BusAddr(0));
        m.mmio_write(&mut bus, regs::CFG9346.offset, Width::W8, 0xc0);
        m.mmio_write(&mut bus, 0, Width::W32, 0);
    });
    assert_eq!(sim.run(ctrl.read_mac_addr(&sim)).unwrap(), Some(MAC));
    // 8169 with an invalid address: None, the caller picks one.
    let (sim, ctrl, _) = world(r8169_model::ModelConfig {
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
            r8169::hw_start::tx_config_value(r8169::Chip::of(ver)) & 0x0007_ffff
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
        assert_ne!(l.pci.read16(PCI_COMMAND) & 4, 0);
        let cap = ExpCap::find(&l.pci).unwrap();
        assert_eq!(
            cap.read16(&l.pci, hw::pci::pcie::PCI_EXP_DEVCTL) & 0x7000,
            5 << 12
        );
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
    assert_eq!(l.ctrl.link().speed, Some(Speed::M1000));
    assert!(
        l.sim
            .logs()
            .iter()
            .any(|(_, s)| s.contains("Link is Up - 1000Mbps/Full"))
    );
    // Pull the cable: LinkChg, then Down.
    l.sim.with_device(|m, _| m.set_link(false));
    assert!(l.sim.irq_asserted());
    let ev = irq(&l.ctrl).take_irq();
    assert!(ev.ours && ev.link_change && !ev.rx && !ev.tx);
    assert!(!l.sim.irq_asserted(), "masked and acknowledged");
    assert_eq!(l.sim.with_device(|m, _| m.isr()), 0);
    assert_eq!(
        l.sim.run(l.ctrl.check_link(&l.sim)).unwrap(),
        LinkEvent::Down
    );
    l.ctrl.irq_enable();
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
            speed: Some(Speed::M1000),
            full_duplex: true
        }
    );
    // A shared-line interrupt that is not ours is left alone.
    let _ = irq(&l.ctrl).take_irq();
    l.ctrl.irq_enable();
    let ev = irq(&l.ctrl).take_irq();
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
        l.ctrl.set_rx_mode(RxMode {
            multicast: &[group],
            ..RxMode::default()
        });
        assert!(
            deliver(&mut l, group),
            "{chip:?}: the hash the driver computed is the one the chip checks"
        );
        assert!(
            !deliver(&mut l, other),
            "{chip:?}: a group in another bucket"
        );
        l.ctrl.set_rx_mode(RxMode {
            promiscuous: true,
            ..RxMode::default()
        });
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
    l.ctrl.set_coalesce(c).unwrap();
    assert_eq!(l.ctrl.coalesce(), Some(c));
    let mut l8125 = live(model(Chip::Rtl8125b));
    assert!(matches!(
        l8125.ctrl.set_coalesce(c),
        Err(Error::Unsupported(Unsupported::Feature))
    ));
    // RXALL: the accept-error bits; no RxChkSum.
    let f = Features {
        rx_all: true,
        rx_csum: false,
        ..Features::LINUX
    };
    l.ctrl.set_features(f);
    let rxc = l
        .sim
        .with_device(|m, _| m.reg(regs::RX_CONFIG.offset, Width::W32)) as u32;
    assert_eq!(rxc & rxcfg::ACCEPT_ERR_MASK, rxcfg::ACCEPT_ERR_MASK);
    assert_eq!(l.ctrl.cp_cmd() & cpcmd::RX_CHK_SUM, 0);
    assert!(l.ctrl.rx_options().rx_all);
    // 8125: VLAN stripping is an RxConfig bit.
    l8125.ctrl.set_features(Features {
        rx_vlan: false,
        ..Features::LINUX
    });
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
        assert_eq!(l.pci.read16(PCI_COMMAND) & 4, 0, "bus master off");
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
    use r8169::fw::{Action, Opcode};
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

/// The control futures are `Send` whenever the caller's types are (D5.4),
/// and their sizes are what an embedder pinning them in a static needs
/// (recorded in the README).
#[test]
fn control_futures_are_send() {
    use hw::NopHal;
    use hw::dma::HostDma;
    use hw::testing::assert_send;
    type M = SyncMmio;
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::<M, D>::new();
    let m = M::new();
    m.write32(regs::TX_CONFIG.offset, 0x541 << 20); // RTL8168h
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x10ec, 0x8168))).unwrap();
    let mut ctrl = Controller::new(m, cfg).unwrap();
    let buf = D::new(vec![0u8; 4096], hw::BusAddr(0x10_0000));
    let mut tx = r8169::TxQueue::new(
        D::new(vec![0u8; 4096], hw::BusAddr(0x20_0000)),
        M::new(),
        64,
        ctrl.chip(),
    )
    .unwrap();
    let mut rx = r8169::RxQueue::new(
        D::new(vec![0u8; 4096], hw::BusAddr(0x30_0000)),
        64,
        ctrl.rx_options(),
    )
    .unwrap();
    {
        let f = ctrl.reset(&hal);
        assert_send(&f);
        std::println!("reset: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.check_link(&hal);
        assert_send(&f);
        std::println!("check_link: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.dump_counters(&hal, &buf);
        assert_send(&f);
        std::println!("dump_counters: {} bytes", core::mem::size_of_val(&f));
    }
    // `up`/`down` borrow the caller's `PciConfig`: `Send` iff it is `Sync`
    // (`sim::pci::ConfigBytes` is not; a kernel's config accessor is).
    let cfg_space = ZeroConfig;
    {
        let f = ctrl.down(&hal, &cfg_space, &mut tx);
        assert_send(&f);
        std::println!("down: {} bytes", core::mem::size_of_val(&f));
    }
    {
        let f = ctrl.up(&hal, &cfg_space, None, &mut tx, &mut rx);
        assert_send(&f);
        std::println!("up: {} bytes", core::mem::size_of_val(&f));
    }
}

/// A configuration space that is `Sync`: reads zero, drops writes. Only
/// the types matter to `assert_send`.
struct ZeroConfig;

impl hw::PciConfig for ZeroConfig {
    fn read32(&self, _: u16) -> u32 {
        0
    }
    fn write32(&self, _: u16, _: u32) {}
}

/// A register file that is `Sync` (`ArrayMmio` keeps `Cell`s, so a future
/// borrowing it is not `Send`): what a kernel's MMIO handle is.
struct SyncMmio(Vec<core::sync::atomic::AtomicU32>);

impl SyncMmio {
    fn new() -> Self {
        Self(
            (0..0x800)
                .map(|_| core::sync::atomic::AtomicU32::new(0))
                .collect(),
        )
    }
    fn word(&self, off: usize) -> &core::sync::atomic::AtomicU32 {
        &self.0[(off / 4) % self.0.len()]
    }
}

impl Mmio for SyncMmio {
    fn read32(&self, offset: usize) -> u32 {
        self.word(offset)
            .load(core::sync::atomic::Ordering::Relaxed)
    }
    fn write32(&self, offset: usize, value: u32) {
        self.word(offset)
            .store(value, core::sync::atomic::Ordering::Relaxed);
    }
    fn read16(&self, offset: usize) -> u16 {
        (self.read32(offset & !3) >> ((offset & 2) * 8)) as u16
    }
    fn write16(&self, offset: usize, value: u16) {
        let sh = (offset & 2) * 8;
        let w = self.read32(offset & !3) & !(0xffff << sh);
        self.write32(offset & !3, w | (u32::from(value) << sh));
    }
    fn read8(&self, offset: usize) -> u8 {
        (self.read32(offset & !3) >> ((offset & 3) * 8)) as u8
    }
    fn write8(&self, offset: usize, value: u8) {
        let sh = (offset & 3) * 8;
        let w = self.read32(offset & !3) & !(0xff << sh);
        self.write32(offset & !3, w | (u32::from(value) << sh));
    }
}
