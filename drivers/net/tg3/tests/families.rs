#![allow(clippy::many_single_char_names)]

//! The families brought up besides the 5705-and-later copper parts: the
//! 5701/5703/5704 (PCI-X, the statistics block DMA, the mbuf pools, the
//! blocks the 5705 lost, the PHY test-pattern reset, the 5701's write
//! read-back and configuration-space SRAM window), the 5714S (the 5780
//! class: PCI-X, 40-bit DMA, an MII SerDes) and the 5906 (the VCPU, the
//! `GRCMBOX_BASE` mailboxes, a FET PHY).

mod common;

use common::*;
use eth::{Duplex, Speed};
use hw::{DmaBuffer, PciConfig, PciKey};
use sim::{DMA_BASE, Sim};
use tg3::bus::{self, Indirect};
use tg3::chip::{Asic, Class, Tso};
use tg3::ctrl::{Config, Controller};
use tg3::phy::PhyFlags;
use tg3::regs::{self, pcix};
use tg3::tx::Segment;
use tg3::{Error, Invalid, TxOpts};
use tg3_model::{Chip, ConfigSpace, ModelConfig, Tg3Model};

fn world_fast(cfg: ModelConfig) -> (S, Ctrl) {
    let sim = Sim::new(Tg3Model::new(cfg), DMA_BASE);
    let mut c = config_for(&sim);
    c.timeouts = fast();
    let ctrl = world_with(&sim, c);
    (sim, ctrl)
}

/// The new model chips, each in the mode the common scaffolding drives
/// (the 5701 on conventional PCI; see the PCI-X test below).
fn new_chips() -> Vec<ModelConfig> {
    [
        Chip::Bcm5701,
        Chip::Bcm5703S,
        Chip::Bcm5704,
        Chip::Bcm5704S,
        Chip::Bcm5714S,
        Chip::Bcm5906,
    ]
    .into_iter()
    .map(|chip| ModelConfig {
        pcix_mode: chip != Chip::Bcm5701,
        ..model(chip)
    })
    .collect()
}

#[test]
fn every_family_is_identified() {
    for (chip, asic, tso, class_5705) in [
        (Chip::Bcm5701, Asic::A5701, Tso::None, false),
        (
            Chip::Bcm5703S,
            Asic::A5703,
            Tso::Firmware { a5705: false },
            false,
        ),
        (
            Chip::Bcm5704,
            Asic::A5704,
            Tso::Firmware { a5705: false },
            false,
        ),
        (Chip::Bcm5714S, Asic::A5714, Tso::Hw1 { bug: true }, true),
        (Chip::Bcm5906, Asic::A5906, Tso::Hw2, true),
    ] {
        let (_, c) = world(model(chip));
        assert_eq!(c.chip().asic(), asic, "{chip:?}");
        assert_eq!(c.chip().tso, tso, "{chip:?}");
        assert_eq!(c.chip().has(Class::PLUS_5705), class_5705, "{chip:?}");
    }
    let (_, c) = world(model(Chip::Bcm5714S));
    assert_eq!(c.chip().info.dma_bits, 40);
    assert!(c.chip().info.pcix);
    let (_, c) = world(model(Chip::Bcm5906));
    assert_eq!(c.chip().mailboxes(), regs::Mailboxes::GRCMBOX);
}

/// Attach, probe, open, link, a frame each way: on every new family.
#[test]
fn every_family_comes_up_and_passes_traffic() {
    for cfg in new_chips() {
        let chip = cfg.chip;
        let mut l = live(cfg);
        assert!(l.ctrl.link().up, "{chip:?}: no link");
        let f = test_frame(300);
        let mut b = l.sim.alloc(f.len(), 64);
        b.write_bytes(0, &f);
        b.sync_for_device(0, f.len());
        let h =
            l.tx.transmit(
                &l.sim,
                core::iter::once(Segment::new(b.bus_addr(), f.len() as u32)),
                TxOpts::default(),
            )
            .expect("transmit");
        let s = l.sb.read(&l.sim);
        assert!(l.tx.complete(s.tx_consumer).is_some(), "{chip:?}");
        assert!(l.tx.done(&h), "{chip:?}");
        let sent = l.sim.with_device(|m, _| m.take_transmitted());
        assert_eq!(sent.len(), 1, "{chip:?}");
        assert_eq!(sent[0].bytes, f, "{chip:?}");
        let g = udp_frame(200);
        let r = l.inject(&g).expect("received");
        assert_eq!(l.rx_bytes(&r), g, "{chip:?}");
        l.repost(&r);
        let (lost, misplaced) = l
            .sim
            .with_device(|m, _| (m.lost_writes(), m.misplaced_mailbox_writes()));
        assert_eq!(lost, 0, "{chip:?}: back-to-back writes lost");
        assert_eq!(
            misplaced, 0,
            "{chip:?}: mailboxes written where there are none"
        );
        let pci = ConfigSpace(&l.sim);
        l.sim.run(l.ctrl.down(&l.sim, &pci)).expect("down");
    }
}

#[test]
fn pci_x_parts_find_their_capability_and_program_it() {
    let l = live(model(Chip::Bcm5704));
    let d = l.ctrl.detected();
    assert!(!d.bus.pcie);
    assert!(d.pcix_mode);
    let cap = d.pcix_cap.expect("PCI-X capability");
    let cmd = ConfigSpace(&l.sim).read16(u16::from(cap) + pcix::CMD);
    // "Make sure PCI-X relaxed ordering bit is clear", 2 KiB reads, no
    // split transactions on the 5704.
    assert_eq!(cmd & pcix::CMD_ERO, 0);
    assert_eq!(cmd & pcix::CMD_MAX_READ, pcix::CMD_READ_2K);
    assert_eq!(cmd & pcix::CMD_MAX_SPLIT, 0);
    // The NIC-resident ring addresses the old parts still need.
    let (std_nic, mini) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::RCVDBDI_STD_BD.offset + 0xc),
            m.reg(regs::RCVDBDI_MINI_BD.offset + 8),
        )
    });
    assert_eq!(std_nic, regs::sram::RX_BUFFER_DESC);
    assert_eq!(mini, regs::bdinfo::FLAGS_DISABLED);
    // On conventional PCI the mode is off.
    let l = live(ModelConfig {
        pcix_mode: false,
        ..model(Chip::Bcm5704)
    });
    assert!(!l.ctrl.detected().pcix_mode);
}

#[test]
fn pre_5705_parts_need_and_fill_a_statistics_block() {
    // Without one, `up` refuses.
    let (sim, mut ctrl) = world(model(Chip::Bcm5704));
    bring_up(&sim, &mut ctrl);
    let mut sb = tg3::StatusBlock::new(sim.alloc(0x50, 64)).unwrap();
    let mut tx = ctrl.tx_queue(sim.alloc(Tx::BYTES, 64)).unwrap();
    let r = ctrl.chip().rings;
    let mut rx = ctrl
        .rx_queue(
            sim.alloc(RxQ::std_bytes(r.std), 64),
            sim.alloc(RxQ::ret_bytes(r.ret), 64),
        )
        .unwrap();
    let pci = ConfigSpace(&sim);
    assert_eq!(
        sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx)),
        Err(Error::Invalid(Invalid::NoStatsBlock))
    );
    // With one, the chip DMAs its counters there.
    let mut l = live(model(Chip::Bcm5704));
    for _ in 0..3 {
        let r = l.inject(&udp_frame(100)).expect("received");
        l.repost(&r);
    }
    let s = l.sb.read_stats().expect("statistics block");
    assert_eq!(s.rx_ucast_packets, 3);
    assert!(s.rx_octets >= 3 * 142);
}

#[test]
fn the_5701_reads_back_every_register_write() {
    let l = live(ModelConfig {
        pcix_mode: false,
        ..model(Chip::Bcm5701)
    });
    assert!(l.ctrl.chip().flush_writes);
    assert!(l.ctrl.detected().flush_writes);
    assert_eq!(
        l.sim.with_device(|m, _| m.lost_write_offsets().to_vec()),
        Vec::<usize>::new()
    );
    // The serial EEPROM sized by its wrap and the address read from it.
    assert!(!l.ctrl.detected().nvram.interface);
    assert_eq!(l.ctrl.mac_addr(), MAC);
}

/// A 5701 in PCI-X mode reaches NIC SRAM only through configuration
/// space: [`bus::needs`] says so before any MMIO, and a controller over
/// [`Indirect`] probes it; one over the bare BAR reads garbage.
#[test]
fn the_5701_in_pci_x_mode_needs_the_config_space_window() {
    let cfg = model(Chip::Bcm5701);
    let sim = Sim::new(Tg3Model::new(cfg), DMA_BASE);
    let pci = ConfigSpace(&sim);
    let mode = bus::needs(&pci).expect("a workaround");
    assert!(!mode.regs);
    let config = Config::for_pci(PciKey::read_from(&pci)).unwrap();
    let io = Indirect::new(bar0(&sim), ConfigSpace(&sim), mode);
    let mut ctrl = Controller::new(io, None, config).expect("attach");
    ctrl.init_pci(&pci).expect("init_pci");
    sim.run(ctrl.probe(&sim, &pci)).expect("probe");
    assert_eq!(ctrl.detected().indirect, Some(mode));
    // The bootcode's configuration came through.
    assert_ne!(ctrl.detected().nic_cfg, 0);
    let mac = sim.run(ctrl.read_mac_addr(&sim)).unwrap();
    assert_eq!(mac, Some(MAC));
    ctrl.set_mac_addr(MAC);
    // Open it too, over the same handle.
    let (mut sb, mut tx, mut rx) = rings_for(&sim, &ctrl);
    let bufs = rx_buffers(&sim, PENDING);
    rx.fill(bufs.iter().map(DmaBuffer::bus_addr));
    sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .expect("up");
    assert_eq!(sim.with_device(|m, _| m.lost_writes()), 0);

    // Over the bare BAR the SRAM window reads garbage: no bootcode
    // configuration is found.
    let sim = Sim::new(Tg3Model::new(model(Chip::Bcm5701)), DMA_BASE);
    let pci = ConfigSpace(&sim);
    let mut ctrl = world_with(&sim, config_for(&sim));
    ctrl.init_pci(&pci).unwrap();
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    assert_eq!(ctrl.detected().nic_cfg, 0);
}

#[test]
fn the_5906_uses_its_vcpu_grcmbox_and_fet() {
    let mut l = live(model(Chip::Bcm5906));
    let phy = *l.ctrl.phy().unwrap();
    assert!(phy.flags.contains(PhyFlags::IS_FET));
    assert!(phy.flags.contains(PhyFlags::TEN_100_ONLY));
    assert_eq!(l.ctrl.link().speed, Some(Speed::M100));
    assert_eq!(l.ctrl.link().duplex, Some(Duplex::Full));
    // The reset told the VCPU (and did not halt it).
    let st = l.sim.with_device(|m, _| m.reg(regs::VCPU_STATUS.offset));
    assert_ne!(st & regs::vcpu::STATUS_INIT_DONE, 0);
    // A recovery goes through the VCPU handshake again.
    l.rx.reset();
    l.rx.fill(l.bufs.iter().map(DmaBuffer::bus_addr));
    let pci = ConfigSpace(&l.sim);
    l.sim
        .run(
            l.ctrl
                .recover(&l.sim, &pci, &mut l.sb, &mut l.tx, &mut l.rx),
        )
        .expect("recover");
    let r = l.inject(&udp_frame(64)).expect("received after recovery");
    l.repost(&r);
    assert_eq!(l.sim.with_device(|m, _| m.misplaced_mailbox_writes()), 0);
}

#[test]
fn a_5906_vcpu_that_never_boots_fails_the_reset() {
    let (sim, mut ctrl) = world_fast(model(Chip::Bcm5906));
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(tg3_model::Fault::NoBootcode));
    let pci = ConfigSpace(&sim);
    let e = sim
        .run(ctrl.reset(&sim, &pci, tg3::ResetKind::Shutdown))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: tg3::Wait::Vcpu,
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn the_5704_phy_reset_runs_the_dsp_test_pattern() {
    let l = live(model(Chip::Bcm5704));
    // The pattern is written, read back, then cleared; the transmitter
    // and master mode restored.
    let (ext, ctrl1000) = l.sim.with_device(|m, _| {
        (
            m.phy_reg(tg3::phy::reg::MII_TG3_EXT_CTRL),
            m.phy_reg(eth::mii::MII_CTRL1000),
        )
    });
    assert_eq!(ext & 0x3000, 0);
    assert_eq!(ctrl1000 & eth::mii::CTL1000_AS_MASTER, 0);
    let t = l.sim.trace();
    let dsp_ctrl_writes = probe::query::count(&t, |r| {
        r.io().is_some_and(|io| {
            io.is_write()
                && io.offset == regs::MAC_MI_COM.offset
                && (io.value >> 26) & 0x3 == 1
                && (io.value >> 16) & 0x1f == u64::from(tg3::phy::reg::MII_TG3_DSP_CONTROL)
        })
    });
    // Four channels: load, commit, read mode, read back; then four clears.
    assert!(dsp_ctrl_writes >= 4 * 4 + 4, "{dsp_ctrl_writes}");
    // Twelve more station-address slots on the 5703/5704.
    let ext0 = l
        .sim
        .with_device(|m, _| m.reg(regs::MAC_EXTADDR_LOW.offset + 11 * 8));
    assert_ne!(ext0, 0);
}

#[test]
fn the_5714s_links_over_its_mii_serdes() {
    let l = live(model(Chip::Bcm5714S));
    let phy = *l.ctrl.phy().unwrap();
    assert!(phy.flags.contains(PhyFlags::MII_SERDES));
    assert_eq!(phy.id, tg3::phy::id::BCM5714);
    assert_eq!(l.ctrl.link().speed, Some(Speed::M1000));
    assert_eq!(l.ctrl.link().flowctrl, eth::pause::FcMode::Full);
    // The signal detect the 5714 needs.
    let lcl = l.sim.with_device(|m, _| m.reg(regs::GRC_LOCAL_CTRL.offset));
    assert_ne!(lcl & regs::grc_lcl::USE_SIG_DETECT, 0);
}
