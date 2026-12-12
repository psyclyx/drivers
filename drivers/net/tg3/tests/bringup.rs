//! Attach, probe, reset, open and link on the three model chips.

mod common;

use common::*;
use hw::{PciConfig, PciKey};
use probe::query;
use sim::{DMA_BASE, Sim};
use tg3::chip::{Asic, Tso};
use tg3::ctrl::{Config, Controller, LinkEvent, State};
use tg3::regs;
use tg3::{Error, ResetKind, Unsupported};
use tg3_model::{Chip, ConfigSpace, ModelConfig, Tg3Model};

const CHIPS: [Chip; 3] = [Chip::Bcm5720, Chip::Bcm5761, Chip::Bcm5751];

#[test]
fn attach_identifies_every_chip_and_writes_nothing() {
    for (chip, asic, tso) in [
        (Chip::Bcm5720, Asic::A5720, Tso::Hw3),
        (Chip::Bcm5761, Asic::A5761, Tso::Hw2),
        (Chip::Bcm5751, Asic::A5750, Tso::Hw1 { bug: true }),
    ] {
        let sim = Sim::new(Tg3Model::new(model(chip)), DMA_BASE);
        let c = world_with(&sim, config_for(&sim));
        assert_eq!(c.chip().asic(), asic, "{chip:?}");
        assert_eq!(c.chip().tso, tso, "{chip:?}");
        assert_eq!(c.state(), State::New);
        assert_eq!(
            query::count(&sim.trace(), |r| r.io().is_some_and(probe::Io::is_write)),
            0,
            "{chip:?}: attach wrote"
        );
    }
}

#[test]
fn table_refuses_foreign_ids() {
    assert!(Config::for_pci(PciKey::new(hw::PciId::new(0x14e4, 0x1234))).is_none());
}

#[test]
fn probe_reads_bootcode_config_nvram_and_phy() {
    for chip in CHIPS {
        let (sim, mut ctrl) = world(model(chip));
        let mac = bring_up(&sim, &mut ctrl);
        assert_eq!(mac, MAC, "{chip:?}");
        let d = ctrl.detected();
        assert!(d.bus.pcie, "{chip:?}");
        assert!(d.tagged, "{chip:?}");
        assert!(d.is_nic && !d.eeprom_wp, "{chip:?}");
        assert!(!d.nvram.absent(), "{chip:?}");
        assert_eq!(d.nvram.size, 256 * 1024, "{chip:?}");
        let phy = ctrl.phy().expect("probed");
        assert_eq!(phy.id, chip.phy_id(), "{chip:?}");
        assert_eq!(phy.addr, 1);
        assert_eq!(ctrl.state(), State::Probed);
        // The tagged status mode reached configuration space.
        let pci = ConfigSpace(&sim);
        assert_ne!(pci.read32(0x68) & regs::misc_host_ctrl::TAGGED_STATUS, 0);
        let events = sim.events();
        assert!(events.iter().any(|e| e.contains("Probed")), "{events:?}");
    }
}

#[test]
fn mac_from_sram_mailbox_wins() {
    let cfg = ModelConfig {
        mac_in_sram: true,
        mac: [0x00, 0x10, 0x18, 0x01, 0x02, 0x03],
        ..model(Chip::Bcm5720)
    };
    let (sim, mut ctrl) = world(cfg);
    assert_eq!(
        bring_up(&sim, &mut ctrl),
        [0x00, 0x10, 0x18, 0x01, 0x02, 0x03]
    );
}

#[test]
fn halt_resets_the_chip_and_completes_the_bootcode_handshake() {
    let (sim, mut ctrl) = world(model(Chip::Bcm5720));
    bring_up(&sim, &mut ctrl);
    let pci = ConfigSpace(&sim);
    sim.clear_trace();
    sim.run(ctrl.reset(&sim, &pci, ResetKind::Shutdown))
        .expect("halt");
    let t = sim.trace();
    let reset =
        query::find_write(&t, regs::GRC_MISC_CFG.offset, |v| v & 1 != 0).expect("core clock reset");
    // MAGIC1 into the firmware mailbox before the reset.
    let magic = query::find_write(&t, regs::TG3PCI_MEM_WIN_DATA.offset, |v| {
        v == u64::from(regs::sram::FIRMWARE_MBOX_MAGIC1)
    })
    .expect("MAGIC1 posted");
    assert!(magic < reset);
    assert_eq!(ctrl.state(), State::Halted);
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.contains("Bootcode") && e.contains("ready")),
        "{ev:?}"
    );
}

#[test]
fn up_links_at_gigabit() {
    for chip in CHIPS {
        let l = live(model(chip));
        let link = l.ctrl.link();
        assert!(link.up, "{chip:?}");
        assert_eq!(link.speed, Some(eth::Speed::M1000), "{chip:?}");
        assert_eq!(link.duplex, Some(eth::Duplex::Full), "{chip:?}");
        assert_eq!(l.ctrl.state(), State::Up);
        // GMII port mode, full duplex.
        let mm = l.sim.with_device(|m, _| m.reg(regs::MAC_MODE.offset));
        assert_eq!(
            mm & regs::mac_mode::PORT_MODE_MASK,
            regs::mac_mode::PORT_MODE_GMII
        );
        assert_eq!(mm & regs::mac_mode::HALF_DUPLEX, 0);
    }
}

#[test]
fn link_loss_and_return_are_events() {
    let mut l = live(model(Chip::Bcm5720));
    l.sim.with_device(|m, cx| m.set_link(cx, false));
    let pci = ConfigSpace(&l.sim);
    assert_eq!(
        l.sim.run(l.ctrl.check_link(&l.sim, &pci)),
        Ok(LinkEvent::Down)
    );
    l.sim.with_device(|m, cx| m.set_link(cx, true));
    assert_eq!(l.wait_link(), Ok(true));
    assert_eq!(l.ctrl.link().speed, Some(eth::Speed::M1000));
}

#[test]
fn foreign_revisions_are_identified_at_attach() {
    // A 5704 (ASIC 0x2) through the 5751 model's MISC_HOST_CTRL.
    let sim = Sim::new(Tg3Model::new(model(Chip::Bcm5751)), DMA_BASE);
    ConfigSpace(&sim).write32(0x68, 0x2003_0000);
    let r = Controller::new(bar0(&sim), None, config_for(&sim));
    // MISC_HOST_CTRL's revision bits are read-only in the model: still a 5750.
    assert!(r.is_ok());
    // Every family Linux knows resolves now (the phylib parts and the 5701
    // A0 included); an unknown ASIC does not.
    for rev in [0x0578_5000, 0x5778_0001, 0x0000] {
        assert!(tg3::Chip::resolve(tg3::ChipRevId(rev)).is_ok(), "{rev:#x}");
    }
    let e = tg3::Chip::resolve(tg3::ChipRevId(0x5000)).unwrap_err();
    assert!(matches!(e, Unsupported::Chip(_)));
}

#[test]
fn a_vanished_function_is_gone_at_attach() {
    let sim = Sim::new(Tg3Model::new(model(Chip::Bcm5720)), DMA_BASE);
    let cfg = config_for(&sim);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        Controller::new(bar0(&sim), None, cfg).err(),
        Some(Error::Gone)
    );
}
