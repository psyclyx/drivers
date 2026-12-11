//! Bring-up scenarios against the model: attach, the BCR handoff, the
//! `#SMI` writes, the descriptor and partition, the flash probe, and
//! reads, writes and erases on each generation and sequencer mix.

mod common;

use common::*;
use hw::Level;
use intel_spi::regs::{BCR, BCR_WPD, HSFSTS_CTL};
use intel_spi::{Config, Controller, Kind, State, Unsupported};
use intel_spi_model::{BCR_BLE, IntelSpiModel, ModelConfig, PrCfg};
use sim::{DMA_BASE, Sim};
use spi_nor::opcode::{SPINOR_OP_BE_4K, SPINOR_OP_READ_FAST, SPINOR_OP_SE};

fn pattern(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(31) ^ seed).collect()
}

#[test]
fn attach_reads_and_writes_nothing() {
    let (sim, spi, _) = world(ModelConfig::cnl());
    let t = sim.trace();
    assert!(sim::trace::only_reads(&t), "{t:?}");
    let d = spi.detected();
    assert!(d.locked && !d.swseq_reg && !d.swseq_erase && d.erase_64k);
    assert!(d.bios_locked);
    assert_eq!(spi.state(), State::New);
}

#[test]
fn init_turns_smi_off_and_lifts_bios_protection() {
    let (sim, mut spi, pci) = world(ModelConfig::cnl());
    assert!(sim.with_device(|d, _| d.smi_enabled()));
    assert!(spi.init_pci(&sim, &pci));
    assert_eq!(sim.with_device(|d, _| d.bcr()) & BCR_WPD, BCR_WPD);
    assert!(!spi.detected().bios_locked);
    spi.init(&sim).unwrap();
    assert!(!sim.with_device(|d, _| d.smi_enabled()));
    assert_eq!(spi.state(), State::Configured);
    assert!(
        sim.events().iter().any(|e| e.contains("New -> Configured")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn bios_lock_enable_keeps_writes_blocked() {
    let (sim, mut spi, pci) = world(ModelConfig {
        bcr: BCR_BLE,
        ..ModelConfig::cnl()
    });
    assert!(!spi.init_pci(&sim, &pci));
    assert!(spi.detected().bios_locked);
    assert!(
        sim.logs()
            .iter()
            .any(|(l, m)| *l == Level::Warn && m.contains("can't disable chip write protection"))
    );
}

#[test]
fn read_only_config_never_touches_bcr() {
    let (sim, mut spi, pci) = world_with(ModelConfig::cnl(), Config::platform(Kind::Cnl));
    assert!(!spi.init_pci(&sim, &pci));
    assert_eq!(hw::PciConfig::read32(&pci, BCR), 0);
}

#[test]
fn descriptor_and_partition() {
    let (sim, mut spi, pci) = world(ModelConfig::cnl());
    let part = bring_up(&sim, &mut spi, &pci);
    assert_eq!(part.size, Some(16 << 20));
    assert!(!part.read_only && !part.protected);
    let d = spi.detected().descriptor.unwrap();
    assert_eq!((d.chip0_size, d.components), (16 << 20, 1));
    let l = spi.detected().layout.unwrap();
    assert_eq!(l.regions()[1].start(), BIOS);
    assert!(l.access.can_read(1) && l.access.can_write(1) && !l.access.can_write(2));
    assert_eq!(spi.flash_size(), Some(16 << 20));
    assert_eq!(spi.state(), State::Ready);
}

#[test]
fn a_protected_range_makes_the_partition_read_only() {
    let mcfg = ModelConfig {
        prs: vec![PrCfg {
            base: 0xf00,
            limit: 0xfff,
            write: true,
            read: false,
        }],
        ..ModelConfig::cnl()
    };
    let (sim, mut spi, pci) = world(mcfg.clone());
    let part = bring_up(&sim, &mut spi, &pci);
    assert!(part.read_only && part.protected);
    let ignoring = Config {
        ignore_protection_status: true,
        ..cfg()
    };
    let (sim, mut spi, pci) = world_with(mcfg, ignoring);
    let part = bring_up(&sim, &mut spi, &pci);
    assert!(!part.read_only);
}

#[test]
fn no_descriptor_is_refused() {
    let (sim, mut spi, pci) = world(ModelConfig {
        descriptor: false,
        ..ModelConfig::cnl()
    });
    spi.init_pci(&sim, &pci);
    spi.init(&sim).unwrap();
    let e = sim.run(spi.probe_layout(&sim)).unwrap_err();
    assert!(
        matches!(e, intel_spi::Error::Unsupported(Unsupported::Descriptor(_))),
        "{e:?}"
    );
}

#[test]
fn flash_probe_follows_sfdp() {
    let (sim, mut spi, pci) = world(ModelConfig::cnl());
    bring_up(&sim, &mut spi, &pci);
    let f = spi.detected().flash.unwrap();
    assert_eq!(f.id, [0xef, 0x40, 0x18]);
    assert_eq!(f.params.size, 16 << 20);
    assert_eq!(f.params.page_size, 256);
    // The flash's 1-1-4 read (6Bh) is not an operation the controller
    // takes; Fast Read is the best shared one.
    assert_eq!(f.read.opcode, SPINOR_OP_READ_FAST);
    // 32 KiB erase (52h) is not either; 4 KiB wins (USE_4K_SECTORS).
    assert_eq!(
        f.erase.map(|e| (e.size, e.opcode)),
        Some((4096, SPINOR_OP_BE_4K))
    );
    assert!(f.params.erase.types.iter().all(|t| t.size != 32768));
    // Without the 4 KiB preference the biggest uniform type.
    let (sim, mut spi, pci) = world_with(
        ModelConfig::cnl(),
        Config {
            use_4k_sectors: false,
            ..cfg()
        },
    );
    bring_up(&sim, &mut spi, &pci);
    let f = spi.detected().flash.unwrap();
    assert_eq!(
        f.erase.map(|e| (e.size, e.opcode)),
        Some((65536, SPINOR_OP_SE))
    );
}

fn round_trip(sim: &S, spi: &mut Spi, addr: u64, len: usize, seed: u8) {
    let start = addr & !(4096 - 1);
    let end = (addr + len as u64).div_ceil(4096) * 4096;
    sim.run(spi.erase(sim, start, end - start)).expect("erase");
    let data = pattern(len, seed);
    sim.run(spi.write(sim, addr, &data)).expect("write");
    let mut back = vec![0u8; len];
    sim.run(spi.read(sim, addr, &mut back)).expect("read");
    assert_eq!(back, data);
    sim.with_device(|d, _| {
        assert_eq!(
            &d.chip().mem()[addr as usize..addr as usize + len],
            &data[..]
        );
    });
}

#[test]
fn read_write_erase_on_cannon_lake() {
    let (sim, mut spi, pci) = world(ModelConfig::cnl());
    bring_up(&sim, &mut spi, &pci);
    // Crossing pages, 64-byte blocks and a 4 KiB boundary.
    round_trip(&sim, &mut spi, BIOS + 0xf90, 700, 1);
    round_trip(&sim, &mut spi, BIOS + 0x2_0000, 5, 2);
    let erased = sim.with_device(|d, _| d.chip().stats().erases);
    sim.run(spi.erase(&sim, BIOS + 0x4_0000, 0x2_0000)).unwrap();
    // 4 KiB sectors: 32 of them.
    assert_eq!(sim.with_device(|d, _| d.chip().stats().erases) - erased, 32);
    assert!(sim.with_device(|d, _| d.stats().fcerr == 0 && d.stats().ael == 0));
}

#[test]
fn sixty_four_k_erase_when_preferred() {
    let (sim, mut spi, pci) = world_with(
        ModelConfig::cnl(),
        Config {
            use_4k_sectors: false,
            ..cfg()
        },
    );
    bring_up(&sim, &mut spi, &pci);
    let before = sim.with_device(|d, _| d.chip().stats().erases);
    sim.run(spi.erase(&sim, BIOS, 0x2_0000)).unwrap();
    assert_eq!(sim.with_device(|d, _| d.chip().stats().erases) - before, 2);
    let e = sim
        .run(spi.erase(&sim, BIOS + 0x1000, 0x1_0000))
        .unwrap_err();
    assert!(
        matches!(e, intel_spi::Error::Invalid(intel_spi::Invalid::Erase(_))),
        "{e:?}"
    );
}

#[test]
fn lynx_point_uses_the_software_sequencer_for_registers() {
    let (sim, mut spi, pci) = world(ModelConfig::lpt());
    assert!(spi.detected().swseq_reg && !spi.detected().erase_64k);
    bring_up(&sim, &mut spi, &pci);
    let st = sim.with_device(|d, _| d.stats());
    assert!(st.sw_cycles > 0, "{st:?}");
    assert_eq!(spi.detected().flash.unwrap().id, [0xef, 0x40, 0x18]);
    round_trip(&sim, &mut spi, BIOS + 0x100, 300, 3);
    // The 64 KiB erase cycle is Broxton's: Lynx Point erases in 4 KiB.
    assert!(
        spi.detected()
            .flash
            .unwrap()
            .params
            .erase
            .types
            .iter()
            .all(|t| t.size != 65536)
    );
}

#[test]
fn software_sequencer_erase_is_an_atomic_wren_sequence() {
    let mcfg = ModelConfig {
        lvscc: 0,
        uvscc: 0,
        ..ModelConfig::lpt()
    };
    let (sim, mut spi, pci) = world(mcfg);
    assert!(spi.detected().swseq_erase);
    bring_up(&sim, &mut spi, &pci);
    round_trip(&sim, &mut spi, BIOS + 0x3000, 64, 4);
    let st = sim.with_device(|d, _| d.stats());
    assert!(st.atomic >= 1, "{st:?}");
    assert_eq!(sim.with_device(|d, _| d.chip().stats().refused), 0);
}

#[test]
fn unlocked_software_sequencer_programs_its_own_menu() {
    let mcfg = ModelConfig {
        locked: false,
        opmenu: [0; 8],
        preop: 0,
        optype: 0,
        ..ModelConfig::lpt()
    };
    let (sim, mut spi, pci) = world(mcfg);
    assert!(!spi.detected().locked);
    bring_up(&sim, &mut spi, &pci);
    round_trip(&sim, &mut spi, BIOS, 16, 5);
    let t = sim.trace();
    assert!(count_writes(&t, 0x98) > 0, "OPMENU0 programmed");
}

#[test]
fn broxton_uses_the_64k_cycle_and_falls_back_without_its_opcode() {
    let mcfg = ModelConfig::bxt();
    let (_, spi, _) = world(mcfg.clone());
    assert!(spi.detected().erase_64k && !spi.detected().swseq_reg);
    let (_, spi, _) = world(ModelConfig {
        lvscc: 0x2005,
        ..mcfg
    });
    assert!(!spi.detected().erase_64k);
}

#[test]
fn cannon_lake_without_erase_opcodes_needs_the_software_sequencer() {
    let model = IntelSpiModel::new(ModelConfig {
        lvscc: 0,
        ..ModelConfig::cnl()
    });
    let sim = Sim::new(model, DMA_BASE);
    let e = Controller::new(sim.mmio(), cfg()).err().unwrap();
    assert_eq!(
        e,
        intel_spi::Error::Unsupported(Unsupported::SwSequencerRequired)
    );
}

#[test]
fn every_cycle_clears_the_stale_status() {
    let (sim, mut spi, pci) = world(ModelConfig::cnl());
    bring_up(&sim, &mut spi, &pci);
    sim.clear_trace();
    let mut b = [0u8; 4];
    sim.run(spi.read(&sim, BIOS, &mut b)).unwrap();
    let t = sim.trace();
    let go = writes(&t, HSFSTS_CTL.offset)[0].1;
    // FCERR | FDONE | AEL written back, FGO, read cycle, 4 bytes.
    assert_eq!(go & 0x7, 0x7);
    assert_eq!(go >> 24 & 0x3f, 3);
    assert_eq!(go >> 16 & 1, 1);
}

/// Linux checks every opcode against a locked menu, WREN included: a
/// firmware menu without it leaves the flash read-only to the spi-nor
/// core (`-EOPNOTSUPP` from the write enable).
#[test]
fn a_locked_menu_without_wren_refuses_writes() {
    let mcfg = ModelConfig {
        opmenu: [0x05, 0x9f, 0x03, 0x5a, 0x01, 0x02, 0x20, 0xd8],
        ..ModelConfig::lpt()
    };
    let (sim, mut spi, pci) = world(mcfg);
    bring_up(&sim, &mut spi, &pci);
    let e = sim.run(spi.erase(&sim, BIOS, 0x1000)).unwrap_err();
    assert_eq!(e, intel_spi::Error::Unsupported(Unsupported::Op(0x06)));
    let mut b = [0u8; 8];
    sim.run(spi.read(&sim, BIOS, &mut b))
        .expect("reads still work");
}
