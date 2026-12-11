//! `probe` audits over the driver: the fence and sync auditors over
//! bring-up and a read/erase/write round, on each generation's map; and
//! a surprise removal at every access of bring-up (registers and
//! configuration space leaving together).
//!
//! The controller has no DMA (data moves through `FDATA`), so the audits
//! assert that the driver issues no DMA access and that every register in
//! its map is correctly `unordered`. The sweep is the real test: an
//! erased flash reads all ones too, so the driver must notice a
//! controller that left from the status registers, never from data.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind as ErrorKind;
use intel_spi::{Config, Controller, Kind};
use intel_spi_model::{IntelSpiModel, ModelConfig};
use probe::fault::{Faulty, FaultyConfig, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

fn scenario(mcfg: ModelConfig) -> (Vec<Stamped>, hw::RegMap) {
    let (sim, mut spi, pci) = world(mcfg);
    bring_up(&sim, &mut spi, &pci);
    sim.run(spi.erase(&sim, BIOS + 0x1000, 0x1000)).unwrap();
    sim.run(spi.write(&sim, BIOS + 0x1100, &[0xa5; 300]))
        .unwrap();
    let mut b = [0u8; 300];
    sim.run(spi.read(&sim, BIOS + 0x1100, &mut b)).unwrap();
    assert_eq!(b, [0xa5; 300]);
    (sim.records(), spi.layout().map)
}

fn assert_clean(t: &[Stamped], map: hw::RegMap) {
    let unfenced: Vec<_> = audit::fences(t, map).collect();
    for u in &unfenced {
        eprint!("{u}\n{}", decode::with(map).span(t, u.dma, u.write));
    }
    assert_eq!(
        unfenced,
        [],
        "intel-spi: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(t, map).collect();
    assert_eq!(unsynced, [], "intel-spi: DMA without sync");
}

#[test]
fn bring_up_and_io_pass_the_fence_and_sync_audits() {
    for m in [ModelConfig::cnl(), ModelConfig::lpt(), ModelConfig::bxt()] {
        let (t, map) = scenario(m);
        assert_clean(&t, map);
    }
}

/// Every name the decoder prints for a bring-up trace comes from the map.
#[test]
fn the_map_names_every_register_bring_up_touches() {
    let (t, map) = scenario(ModelConfig::lpt());
    for s in &t {
        if let Some(io) = s.record.io() {
            assert!(
                hw::regmap::lookup(map, io.offset).is_some(),
                "unmapped offset {:#x}",
                io.offset
            );
        }
    }
}

/// Every bound bring-up can wait on (Linux's) is far below this.
const HANG: Duration = Duration::from_secs(600);

/// `init_pci`, `init`, the descriptor, the flash and a 100-byte read with
/// the controller (and its configuration space) gone after `k` accesses.
fn removed_after(mcfg: &ModelConfig, k: u64) -> (Result<(), intel_spi::Error>, u64, u64) {
    let model = IntelSpiModel::new(mcfg.clone());
    let pci = model.pci_config();
    let sim = Sim::new(model, DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let cfgs = FaultyConfig::new(&pci, &removal);
    let config = Config {
        kind: mcfg.kind,
        ..cfg()
    };
    let r = sim.run_within(HANG, async {
        let mut spi = Controller::new(&regs, config)?;
        spi.init_pci(&sim, &cfgs);
        spi.init(&sim)?;
        spi.probe_layout(&sim).await?;
        spi.probe_flash(&sim).await?;
        let mut b = [0u8; 100];
        spi.read(&sim, BIOS + 0x40, &mut b).await?;
        Ok::<(), intel_spi::Error>(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("intel-spi: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

fn sweep(mcfg: &ModelConfig) {
    let (r, clean, lost) = removed_after(mcfg, u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 50, "bring-up made {clean} accesses");
    eprintln!(
        "intel-spi {:?}: clean bring-up makes {clean} accesses",
        mcfg.kind
    );
    for k in 0..=clean {
        let (r, _, lost) = removed_after(mcfg, k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                ErrorKind::Gone,
                "gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "gone after {k} of {clean}: {lost} lost reads and Ok"
            ),
        }
    }
}

#[test]
fn surprise_removal_during_cannon_lake_bring_up_is_gone() {
    sweep(&ModelConfig::cnl());
}

#[test]
fn surprise_removal_during_lynx_point_bring_up_is_gone() {
    sweep(&ModelConfig::lpt());
}

#[test]
fn a_sweep_covers_the_generations() {
    assert_eq!(ModelConfig::bxt().kind, Kind::Bxt);
    sweep(&ModelConfig::bxt());
}
