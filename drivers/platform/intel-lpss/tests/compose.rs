//! Composition with the host controller's driver, as a kernel would do
//! it: `pure-intel-lpss` releases the function and hands over its window,
//! `pure-i2c-designware` drives the DesignWare controller in it. Both
//! crates are dev-dependencies here only; neither depends on the other.

use hw::{PciId, PciKey, Window};
use i2c::{Addr, Client};
use i2c_designware_model::DesignWareModel;
use i2c_model::Eeprom;
use intel_lpss::quirks::PCI_IDS;
use intel_lpss::{Board, Config, Controller, Function, LPSS_PRIV_OFFSET, Props};
use intel_lpss_model::{LpssModel, ModelConfig};
use sim::{DMA_BASE, Sim};

const EEPROM: Addr = Addr::new(0x50);
const ADL_I2C: PciId = PciId::new(0x8086, 0x51e8);

fn world() -> Sim<LpssModel<DesignWareModel>> {
    let dw = DesignWareModel::new(i2c_designware_model::ModelConfig::default())
        .with(EEPROM, Eeprom::from_fn(|i| i ^ 0x5a));
    Sim::new(LpssModel::new(ModelConfig::i2c(), dw), DMA_BASE)
}

#[test]
fn lpss_then_designware_reads_an_eeprom() {
    let sim = world();
    let key = PciKey::new(ADL_I2C);
    let mut lpss = Controller::new(
        Window::new(sim.mmio(), LPSS_PRIV_OFFSET),
        Config::for_pci(key, 0xfe03_0000).unwrap(),
    )
    .unwrap();
    assert_eq!(lpss.function(), Function::I2c);
    let dw_cfg = i2c_designware::Config::for_pci(key).expect("its LPSS row");
    // In reset the DesignWare registers read zero: not a DesignWare part.
    let early = i2c_designware::Controller::new(Window::new(sim.mmio(), 0), dw_cfg);
    assert!(matches!(
        early.err(),
        Some(i2c_designware::Error::Unsupported(
            i2c_designware::Unsupported::ComponentType(0)
        ))
    ));
    lpss.init(&sim).unwrap();
    let cells = lpss.cells();
    let mut dw = i2c_designware::Controller::new(Window::new(sim.mmio(), cells.dev.start), dw_cfg)
        .expect("attaches once released");
    sim.run(dw.init(&sim)).unwrap();
    let mut b = [0u8; 4];
    sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0x20], &mut b))
        .unwrap();
    assert_eq!(b, [0x20 ^ 0x5a, 0x21 ^ 0x5a, 0x22 ^ 0x5a, 0x23 ^ 0x5a]);

    // Suspend: the function is held in reset; resume and re-initialise
    // the controller (Linux's runtime resume does `i2c_dw_init`).
    let ctx = lpss.suspend(&sim).unwrap();
    let mut b = [0u8; 1];
    assert!(
        sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0], &mut b))
            .is_err()
    );
    lpss.resume(&sim, &ctx);
    sim.run(dw.init(&sim)).unwrap();
    sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0], &mut b))
        .unwrap();
    assert_eq!(b, [0x5a]);
    assert!(sim.with_device(|d, _| d.stats().in_reset_accesses) > 0);
}

/// The two crates carry Linux's LPSS I2C rows independently; they agree
/// for every id: the same input clock and software-node timings.
#[test]
fn lpss_and_designware_rows_agree() {
    let mut n = 0;
    for &(id, board) in PCI_IDS {
        let info = board.info();
        let Props::I2c {
            sda_hold_ns,
            sda_fall_ns,
            scl_fall_ns,
        } = info.props
        else {
            continue;
        };
        n += 1;
        let dw = i2c_designware::board_for(PciKey::new(PciId::new(0x8086, id)))
            .unwrap_or_else(|| panic!("{id:#06x}: no DesignWare row"));
        assert!(dw.is_lpss(), "{id:#06x}");
        assert_eq!(
            dw.clk_khz.map(|k| u64::from(k) * 1000),
            Some(info.clk_rate),
            "{id:#06x}"
        );
        assert_eq!(
            (dw.sda_hold_ns, dw.sda_fall_ns, dw.scl_fall_ns),
            (sda_hold_ns, sda_fall_ns, scl_fall_ns),
            "{id:#06x} ({board:?})"
        );
    }
    assert_eq!(n, 190);
    assert_eq!(Board::EhlI2c.info().function(), Function::I2c);
}
