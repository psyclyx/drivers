//! The whole stack with no operating system underneath: `halos-i2c-designware`
//! driving the DesignWare model in `halos-sim`, with an SMBus EEPROM on the
//! bus, through the `halos-i2c` client helpers and the SMBus emulation.
//! Builds for `wasm32-wasip1` and runs under wasmtime (or natively; it is
//! ordinary Rust).
//!
//!     cargo build -p halos-i2c-designware-model --example designware_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/designware_wasm_demo.wasm

use hw::Instant;
use i2c::{Addr, Client, Emulated, I2c, Msg};
use i2c_designware::{Config, Controller, FwTimings};
use i2c_designware_model::{DesignWareModel, Fault, ModelConfig};
use i2c_model::Eeprom;
use sim::{DMA_BASE, Sim};

fn main() {
    let spd = Addr::new(0x50);
    let model = DesignWareModel::new(ModelConfig {
        tx_fifo_depth: 16,
        rx_fifo_depth: 16,
        ..ModelConfig::default()
    })
    .with(spd, Eeprom::from_fn(|i| i.wrapping_mul(3)));
    let sim = Sim::new(model, DMA_BASE);

    // An Alder Lake-P LPSS I2C function, as Linux configures it: the
    // clock and timings `intel-lpss` gives `i2c-designware-platdrv`
    // (`bxt_i2c_info`).
    let fw = FwTimings {
        bus_freq_hz: None,
        sda_hold_ns: 42,
        sda_fall_ns: 171,
        scl_fall_ns: 208,
    };
    let cfg = Config::for_platform(Some(133_000), &fw);
    let mut dw = Controller::new(sim.mmio(), cfg).expect("DesignWare present");
    sim.run(dw.init(&sim)).expect("init");
    let hw = dw.info();
    println!(
        "designware: version {:#010x}, FIFO {}/{}, SS {}:{} FS {}:{}, SDA hold {:#x}, SCL {} Hz by the counts (fall times excluded)",
        hw.comp_version,
        hw.geometry.tx_fifo_depth,
        hw.geometry.rx_fifo_depth,
        hw.timings.counts.ss_hcnt,
        hw.timings.counts.ss_lcnt,
        hw.timings.counts.fs_hcnt,
        hw.timings.counts.fs_lcnt,
        hw.sda_hold,
        sim.with_device(|d, _| d.scl_hz())
    );

    let client = Client::new(spd);
    sim.run(dw.transfer(&sim, &mut [Msg::write(spd, b"\x40hello, wasm")]))
        .expect("write");
    let mut back = [0u8; 11];
    sim.run(client.write_read(&mut dw, &sim, &[0x40], &mut back))
        .expect("read back");
    println!(
        "eeprom @0x40: {:?} after {:?} virtual",
        core::str::from_utf8(&back).unwrap_or("?"),
        sim.now().since(Instant::ZERO)
    );

    let mut emu = Emulated(&mut dw);
    let word = sim
        .run(client.read_word_data(&mut emu, &sim, 0x02))
        .expect("SMBus read word");
    println!("smbus read word @0x02: {word:#06x}");

    sim.with_device(|d, _| d.inject(Fault::ArbitrationLost { times: 1 }));
    let byte = sim
        .run(client.read_byte_data(&mut emu, &sim, 0x03))
        .expect("retried after arbitration loss");
    println!("smbus read byte @0x03 after one lost arbitration: {byte:#04x}");

    let r = sim.run(Client::new(Addr::new(0x51)).send(&mut dw, &sim, &[0]));
    println!("nothing at 0x51: {}", r.expect_err("NOACK"));
    let s = sim.with_device(|d, _| d.stats());
    println!(
        "bus: {} STARTs, {} STOPs, {} bytes written, {} read, {} aborts, max TX level {}",
        s.starts, s.stops, s.bytes_written, s.bytes_read, s.aborts, s.max_tx_level
    );
}
