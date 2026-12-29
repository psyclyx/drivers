//! Composition with the host controller's driver, as a kernel would do
//! it (Linux: `intel-lpss-pci` creates the `i2c_designware` cell with a
//! clock and a software node, `i2c-designware-platdrv` binds it):
//! `halos-intel-lpss` releases the function, hands over its window and
//! says its input clock and `i2c-*-ns` properties; `halos-i2c-designware`
//! takes those as plain `Config` and drives the DesignWare controller in
//! the window. Both crates are dev-dependencies here only; neither
//! depends on the other.

use hw::{PciId, PciKey, Window};
use i2c::{Addr, Client};
use i2c_designware::FwTimings;
use i2c_designware_model::DesignWareModel;
use i2c_model::Eeprom;
use intel_lpss::quirks::PCI_IDS;
use intel_lpss::{Board, Config, Controller, Function, Info, LPSS_PRIV_OFFSET, Props};
use intel_lpss_model::{LpssModel, ModelConfig};
use sim::{DMA_BASE, Sim};

const EEPROM: Addr = Addr::new(0x50);
const ADL_I2C: PciId = PciId::new(0x8086, 0x51e8);

/// What the kernel glue does between the two drivers: `intel-lpss`'s
/// clock (Hz) and I2C properties become `i2c-designware`'s platform
/// configuration (`dw_i2c_plat_probe`); `None` for a UART or SPI row.
fn designware_config(info: &Info, clk_hz: u64) -> Option<i2c_designware::Config> {
    let Props::I2c {
        sda_hold_ns,
        sda_fall_ns,
        scl_fall_ns,
    } = info.props
    else {
        return None;
    };
    let fw = FwTimings {
        bus_freq_hz: None,
        sda_hold_ns,
        sda_fall_ns,
        scl_fall_ns,
    };
    let clk_khz = u32::try_from(clk_hz / 1000).ok().filter(|&k| k != 0);
    Some(i2c_designware::Config::for_platform(clk_khz, &fw))
}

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
    // The LPSS function is not an i2c-designware-pcidrv function.
    assert!(i2c_designware::Config::for_pci(key).is_none());
    let dw_cfg = designware_config(&lpss.config().info, lpss.clock_rate().unwrap())
        .expect("an I2C function");
    // bxt_i2c_info: 133 MHz, SDA hold 42 ns = 6 cycles.
    assert_eq!(dw_cfg.clk_khz, Some(133_000));
    assert_eq!(dw_cfg.sda_hold_time, 6);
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

/// Every LPSS I2C row of `intel_lpss_pci_ids[]`, composed: the clock and
/// properties `intel-lpss` gives become exactly the DesignWare platform
/// configuration Linux computes (clock in kHz, fall times, the SDA hold
/// converted with `DIV_S64_ROUND_CLOSEST`), and no LPSS id is also an
/// `i2c-designware-pcidrv` id (one driver binds each function).
#[test]
fn every_lpss_i2c_row_composes_into_a_designware_config() {
    let mut n = 0;
    for &(id, board) in PCI_IDS {
        let key = PciKey::new(PciId::new(0x8086, id));
        assert!(
            i2c_designware::Config::for_pci(key).is_none(),
            "{id:#06x} is bound by both"
        );
        let info = board.info();
        let Some(dw) = designware_config(&info, info.clk_rate) else {
            assert_ne!(info.function(), Function::I2c, "{id:#06x}");
            continue;
        };
        n += 1;
        let Props::I2c {
            sda_hold_ns,
            sda_fall_ns,
            scl_fall_ns,
        } = info.props
        else {
            unreachable!()
        };
        let khz = info.clk_rate / 1000;
        assert_eq!(dw.clk_khz.map(u64::from), Some(khz), "{id:#06x}");
        assert_eq!(
            (dw.sda_fall_ns, dw.scl_fall_ns),
            (sda_fall_ns, scl_fall_ns),
            "{id:#06x} ({board:?})"
        );
        let hold = (khz * u64::from(sda_hold_ns) + 500_000) / 1_000_000;
        assert_eq!(u64::from(dw.sda_hold_time), hold, "{id:#06x} ({board:?})");
        assert_eq!(dw.board.chip, i2c_designware::Chip::Platform);
        assert_eq!(dw.bus_freq_hz, 400_000);
        assert!(dw.validate().is_ok());
    }
    assert_eq!(n, 190);
    assert_eq!(Board::EhlI2c.info().function(), Function::I2c);
}
