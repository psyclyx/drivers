//! The chipset fixups of `ahci_init_one()`, `ahci_pci_save_initial_config()`,
//! `ahci_pci_reset_controller()` and `ahci_pci_init_controller()`, against
//! the HBA model and its configuration space ([`HbaConfig`]).

mod common;

use ahci::ctrl::Config;
use ahci::error::Error;
use ahci::quirks::{
    self, PciId, PciKey, Quirks, abar_index, bar, ich6, mcp89_apple, remap, vendor,
};
use ahci::regs::{PORT_IRQ_MASK, PORT_IRQ_STAT, PORT_STRIDE};
use ahci_model::{HbaConfig, ModelConfig};
use common::*;
use hw::Mmio;

fn key(id: PciId) -> PciKey {
    PciKey::new(id).with_class(quirks::class::SATA_AHCI)
}

#[test]
fn abar_index_follows_ahci_init_one() {
    assert_eq!(abar_index(quirks::QEMU_ICH9), bar::STANDARD);
    assert_eq!(abar_index(PciId::new(vendor::STMICRO, 0xcc06)), 0);
    assert_eq!(abar_index(PciId::new(vendor::ENMOTUS, 0x8000)), 2);
    assert_eq!(abar_index(PciId::new(vendor::CAVIUM, 0xa01c)), 0);
    assert_eq!(abar_index(PciId::new(vendor::CAVIUM, 0xa084)), 4);
    assert_eq!(abar_index(PciId::new(vendor::LOONGSON, 0x7a08)), 0);
    assert_eq!(abar_index(PciId::new(vendor::CAVIUM, 0xa01d)), 5);
    // Ids are unique.
    for (i, (a, _)) in quirks::ABAR_ROWS.iter().enumerate() {
        assert!(quirks::ABAR_ROWS[i + 1..].iter().all(|(b, _)| a != b));
    }
}

#[test]
fn jmb361_is_forced_to_one_port() {
    let cfg = Config::for_pci(key(PciId::new(vendor::JMICRON, 0x2361))).expect("binds");
    assert_eq!(cfg.force_port_map, 1);
    assert_eq!(cfg.mask_port_map, 0);
    // PI says two ports; the driver uses one.
    let model = ModelConfig {
        ports: 2,
        ..ModelConfig::default()
    };
    let (_sim, ctrl) = world_with(
        model,
        Config {
            timeouts: fast(),
            ..cfg
        },
    );
    assert_eq!(ctrl.port_map(), 1);
    // Its siblings are not.
    let other = Config::for_pci(key(PciId::new(vendor::JMICRON, 0x2362))).unwrap();
    assert_eq!((other.force_port_map, other.mask_port_map), (0, 0));
}

#[test]
fn marvell_pata_port_is_masked_and_quieted() {
    for (device, mask, pata) in [(0x6145u16, 0xfu32, 4u8), (0x6121, 0x3, 2)] {
        let cfg = Config::for_pci(key(PciId::new(vendor::MARVELL, device))).expect("binds");
        assert!(cfg.quirks.contains(Quirks::MV_PATA));
        assert_eq!(cfg.mask_port_map, mask);
        assert_eq!(cfg.mv_pata_port, Some(pata));
        let model = ModelConfig {
            ports: pata + 1,
            pata_port: Some(pata),
            disks: vec![None; usize::from(pata) + 1],
            ..ModelConfig::default()
        };
        let (sim, ctrl) = world_with(
            model,
            Config {
                timeouts: fast(),
                ..cfg
            },
        );
        assert_eq!(ctrl.port_map(), mask, "the PATA port is not an AHCI port");
        let ie = PORT_IRQ_MASK.at(usize::from(pata), PORT_STRIDE).offset;
        let is = PORT_IRQ_STAT.at(usize::from(pata), PORT_STRIDE).offset;
        assert_ne!(ctrl.mmio().read32(is), 0, "the model asserts it");
        sim.clear_trace();
        sim.run(ctrl.reset(&sim)).expect("reset");
        let t = sim.trace();
        assert!(find_write(&t, ie, |v| v == 0).is_some(), "PxIE masked");
        assert!(
            find_write(&t, is, |v| v != 0).is_some(),
            "PxIS acknowledged"
        );
        assert_eq!(ctrl.mmio().read32(ie), 0);
        assert_eq!(ctrl.mmio().read32(is), 0);
    }
    // No PATA port, no such writes.
    let (sim, ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).expect("reset");
    let ie4 = PORT_IRQ_MASK.at(4, PORT_STRIDE).offset;
    assert!(find_write(&sim.trace(), ie4, |_| true).is_none());
}

#[test]
fn ich6_in_combined_mode_is_left_to_piix() {
    let ich6 = PciId::new(vendor::INTEL, 0x2652);
    let ahci_mode = HbaConfig::new(ich6, PciId::new(0, 0)).with_ich_map(0x40);
    assert!(Config::for_pci_function(&ahci_mode).is_some());
    let combined = HbaConfig::new(ich6, PciId::new(0, 0)).with_ich_map(0x41);
    assert!(Config::for_pci_function(&combined).is_none());
    assert!(ich6::combined_mode(PciId::new(vendor::INTEL, 0x2653), 2));
    // Only ICH6 is keyed on MAP.
    let ich9 = HbaConfig::new(quirks::QEMU_ICH9, PciId::new(0, 0)).with_ich_map(0x03);
    let cfg = Config::for_pci_function(&ich9).expect("binds");
    assert_eq!(cfg, Config::for_pci(PciKey::read_from(&ich9)).unwrap());
    // Nothing was written deciding it.
    assert!(combined.writes().is_empty() && ich9.writes().is_empty());
}

#[test]
fn mcp89_apple_is_switched_to_ahci_mode() {
    let pci = HbaConfig::mcp89_apple();
    let k = PciKey::read_from(&pci);
    assert!(mcp89_apple::matches(k));
    assert!(
        !mcp89_apple::matches(PciKey::new(k.id)),
        "Apple subsystem only"
    );
    assert_ne!(
        k.class,
        quirks::class::SATA_AHCI,
        "the BIOS left it in IDE mode"
    );
    assert_eq!(
        Config::for_pci(k).unwrap().quirks,
        Quirks::NO_FPDMA_AA,
        "board_ahci_mcp89"
    );
    assert!(mcp89_apple::enable(&pci));
    assert!(pci.mcp89_in_ahci_mode());
    let k = PciKey::read_from(&pci);
    assert_eq!(k.class, quirks::class::SATA_AHCI);
    // The order: unlock, gate, value, ungate, lock.
    let regs: Vec<u16> = pci.writes().iter().map(|w| w.0).collect();
    assert_eq!(regs, [0xf8, 0x54c, 0x4a4, 0x54c, 0xf8]);
    assert_eq!(pci.peek32(mcp89_apple::REG_F8) & (1 << 27), 0);
    assert_eq!(pci.peek32(mcp89_apple::REG_54C) & (1 << 12), 0);
    assert_eq!(pci.peek32(mcp89_apple::REG_4A4), 0x0106_0142);
    // A function that left the bus: nothing written.
    let gone = HbaConfig::mcp89_apple();
    gone.vanish();
    assert!(!mcp89_apple::enable(&gone));
    assert_eq!(gone.writes(), []);
}

#[test]
fn intel_pcs_quirk_enables_the_mapped_ports_after_reset() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert!(ctrl.quirks().contains(Quirks::INTEL_PCS_QUIRK));
    bring_up(&sim, &ctrl);
    let pci = HbaConfig::new(quirks::QEMU_ICH9, PciId::new(0, 0)).with_pcs(0x3f, 0x01);
    assert_eq!(ctrl.init_pci(&pci), Ok(true));
    assert_eq!(pci.pcs(), 0x3f);
    // Already enabled: no write.
    let n = pci.writes().len();
    assert_eq!(ctrl.init_pci(&pci), Ok(false));
    assert_eq!(pci.writes().len(), n);
    // Gone: nothing written.
    let gone = HbaConfig::new(quirks::QEMU_ICH9, PciId::new(0, 0)).with_pcs(0x3f, 0);
    gone.vanish();
    assert_eq!(ctrl.init_pci(&gone), Err(Error::Gone));
    assert_eq!(gone.writes(), []);
    // Without the quirk the register is not touched.
    let (_sim, plain) = world_with(ModelConfig::default(), Config::new(Quirks::NONE));
    let pci = HbaConfig::new(quirks::QEMU_ICH9, PciId::new(0, 0)).with_pcs(0x3f, 0);
    assert_eq!(plain.init_pci(&pci), Ok(false));
    assert_eq!(pci.pcs(), 0);
}

#[test]
fn intel_rst_remapped_nvme_is_detected() {
    const NVME: u32 = remap::CLASS_STORAGE_EXPRESS;
    let model = ModelConfig {
        remap: Some([NVME, 0, NVME]),
        ..ModelConfig::default()
    };
    let (_sim, ctrl) = world(model.clone());
    let big = remap::MIN_BAR_LEN;
    let d = ctrl.detect(quirks::QEMU_ICH9, bar::STANDARD, big);
    assert_eq!(d.remapped_nvme, 2);
    assert!(d.no_msi());
    // The configuration is unchanged: the caller acts on `no_msi`.
    assert!(!ctrl.quirks().contains(Quirks::NO_MSI));
    // Linux's preconditions: Intel, BAR5, at least 512 KiB.
    assert_eq!(
        ctrl.detect(quirks::QEMU_ICH9, bar::STANDARD, big - 1)
            .remapped_nvme,
        0
    );
    assert_eq!(ctrl.detect(quirks::QEMU_ICH9, 2, big).remapped_nvme, 0);
    assert_eq!(
        ctrl.detect(PciId::new(vendor::AMD, 0x7901), bar::STANDARD, big)
            .remapped_nvme,
        0
    );
    // A non-NVMe class is not counted; no VSCAP bit, nothing at all.
    let (_sim, ctrl) = world(ModelConfig {
        remap: Some([0x01_0601, 0, 0]),
        ..ModelConfig::default()
    });
    assert_eq!(
        ctrl.detect(quirks::QEMU_ICH9, bar::STANDARD, big)
            .remapped_nvme,
        0
    );
    let (_sim, ctrl) = world(ModelConfig::default());
    assert!(!ctrl.detect(quirks::QEMU_ICH9, bar::STANDARD, big).no_msi());
}
