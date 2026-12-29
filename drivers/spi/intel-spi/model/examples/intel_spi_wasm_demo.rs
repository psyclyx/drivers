//! The whole stack with no operating system underneath: `halos-intel-spi`
//! driving the PCH SPI controller model (and the flash behind it) through
//! `halos-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively; it is ordinary Rust).
//!
//!     cargo build -p halos-intel-spi-model --example intel_spi_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/intel_spi_wasm_demo.wasm

use intel_spi::{Config, Controller, Kind};
use intel_spi_model::{IntelSpiModel, ModelConfig};
use sim::{BusAddr, Sim};

fn main() {
    let model = IntelSpiModel::new(ModelConfig::cnl());
    let pci = model.pci_config();
    let sim = Sim::new(model, BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let mut spi =
        Controller::new(sim.mmio(), Config::platform(Kind::Cnl).writeable()).expect("attach");
    println!(
        "attach: locked {}, erase through the {} sequencer, 64K cycle {}",
        spi.detected().locked,
        if spi.detected().swseq_erase {
            "software"
        } else {
            "hardware"
        },
        spi.detected().erase_64k
    );
    println!("BCR.WPD set: {}", spi.init_pci(&sim, &pci));
    spi.init(&sim).expect("init");
    let part = sim.run(spi.probe_layout(&sim)).expect("descriptor");
    let d = spi.detected().descriptor.expect("descriptor");
    println!(
        "descriptor: {} component(s), chip 0 {} MiB; BIOS partition {:?} read-only {}",
        d.components,
        d.chip0_size >> 20,
        part.size,
        part.read_only
    );
    for (i, r) in spi
        .detected()
        .layout
        .expect("layout")
        .regions()
        .iter()
        .enumerate()
    {
        if r.base <= r.limit {
            println!("  region {i}: {:#09x}..{:#09x}", r.start(), r.end());
        }
    }
    let flash = sim.run(spi.probe_flash(&sim)).expect("flash");
    println!(
        "flash: JEDEC {:02x?}, {} MiB, page {} B, read opcode {:#04x}, erase {:?}",
        flash.id,
        flash.params.size >> 20,
        flash.params.page_size,
        flash.read.opcode,
        flash.erase.map(|e| (e.size, e.opcode))
    );
    let addr = 0x10_0000;
    sim.run(spi.erase(&sim, addr, 0x1000)).expect("erase");
    let msg = b"hello from a pure driver";
    sim.run(spi.write(&sim, addr, msg)).expect("write");
    let mut back = [0u8; 24];
    sim.run(spi.read(&sim, addr, &mut back)).expect("read");
    println!("read back: {:?}", core::str::from_utf8(&back).unwrap());
    match sim.run(spi.write(&sim, 0x1000, b"ME")) {
        Err(e) => println!("write into the ME region: {e}"),
        Ok(()) => println!("write into the ME region went through"),
    }
    println!("virtual time: {:?}", sim.now());
}
