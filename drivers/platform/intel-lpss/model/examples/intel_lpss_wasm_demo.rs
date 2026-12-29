//! The whole stack with no operating system underneath: `halos-intel-lpss`
//! bringing an LPSS function out of reset and `halos-i2c-designware`
//! driving the DesignWare controller behind it, an EEPROM on the bus, all
//! through `halos-sim`; built for `wasm32-wasip1` and run under wasmtime
//! (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-intel-lpss-model --example intel_lpss_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/intel_lpss_wasm_demo.wasm

use hw::{PciId, PciKey, Window};
use i2c::{Addr, Client};
use i2c_designware_model::DesignWareModel;
use i2c_model::Eeprom;
use intel_lpss::{Config, Controller, Function, LPSS_PRIV_OFFSET, Props};
use intel_lpss_model::{LpssModel, ModelConfig};
use sim::{BusAddr, Sim};

fn main() {
    let mut dw = DesignWareModel::new(i2c_designware_model::ModelConfig::default());
    dw.bus_mut()
        .attach(Addr::new(0x50), Eeprom::from_fn(|i| i ^ 0x5a));
    let sim = Sim::new(LpssModel::new(ModelConfig::i2c(), dw), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    // Alder Lake-P I2C0.
    let key = PciKey::new(PciId::new(0x8086, 0x51e8));
    let cfg = Config::for_pci(key, 0xfe03_0000).expect("an LPSS row");
    let mut lpss = Controller::new(Window::new(sim.mmio(), LPSS_PRIV_OFFSET), cfg).expect("caps");
    println!(
        "LPSS function: {:?} ({}), iDMA {}, input clock {} MHz",
        lpss.function(),
        lpss.function().cell_name(),
        lpss.has_idma(),
        cfg.info.clk_rate / 1_000_000
    );
    // The kernel glue: the cell's clock and software node become the
    // DesignWare platform configuration (`dw_i2c_plat_probe`).
    let Props::I2c {
        sda_hold_ns,
        sda_fall_ns,
        scl_fall_ns,
    } = cfg.info.props
    else {
        unreachable!("an I2C row")
    };
    println!("  software node: i2c-sda-hold-time-ns = {sda_hold_ns}");
    let clk_khz = u32::try_from(lpss.clock_rate().expect("clock") / 1000).ok();
    let dw_cfg = i2c_designware::Config::for_platform(
        clk_khz,
        &i2c_designware::FwTimings {
            bus_freq_hz: None,
            sda_hold_ns,
            sda_fall_ns,
            scl_fall_ns,
        },
    );
    let before = i2c_designware::Controller::new(sim.mmio(), dw_cfg);
    println!("DesignWare attach while in reset: {:?}", before.err());
    lpss.init(&sim).expect("init");
    let cells = lpss.cells();
    println!(
        "out of reset; host controller at BAR0 {:#x?}, iDMA at {:#x?}",
        cells.dev, cells.idma
    );
    assert_eq!(cells.function, Function::I2c);
    let mut dw = i2c_designware::Controller::new(Window::new(sim.mmio(), cells.dev.start), dw_cfg)
        .expect("DesignWare attach");
    sim.run(dw.init(&sim)).expect("init");
    let mut buf = [0u8; 8];
    sim.run(Client::new(Addr::new(0x50)).write_read(&mut dw, &sim, &[0x10], &mut buf))
        .expect("eeprom read");
    println!("EEPROM 0x10..0x18 through LPSS + DesignWare: {buf:02x?}");
    lpss.set_latency_tolerance(Some(500)).expect("ltr");
    println!("LTR (active, idle): {:x?}", lpss.ltr());
    let ctx = lpss.suspend(&sim).expect("suspend");
    lpss.resume(&sim, &ctx);
    println!(
        "suspend/resume: {:?}; virtual time {:?}",
        lpss.state(),
        sim.now()
    );
}
