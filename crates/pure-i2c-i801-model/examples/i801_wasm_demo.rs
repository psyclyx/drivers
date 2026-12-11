//! The whole stack with no operating system underneath: `pure-i2c-i801`
//! driving the ICH9 SMBus model with q35's eight SPD EEPROMs in
//! `pure-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively; it is ordinary Rust).
//!
//!     cargo build -p pure-i2c-i801-model --example i801_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/i801_wasm_demo.wasm

use pure_i2c::{Addr, Client, ReadWrite};
use pure_i2c_i801::{Config, Controller, SmbusBar};
use pure_i2c_i801_model::{I801Model, SimPci};
use pure_sim::{BusAddr, Instant, Sim};

fn main() {
    let sim = Sim::new(I801Model::q35(), BusAddr(0x1000_0000));
    let pci = SimPci(sim.clone());
    let cfg = Config::for_pci_config(&pci).expect("an i801");
    println!(
        "smbus: {} features {:?} at {:?}",
        cfg.pci_id,
        cfg.features,
        SmbusBar::read_from(&pci)
    );
    let mut smbus = Controller::new(sim.mmio(), pci, cfg).expect("attach");
    smbus.init_pci(&sim).expect("init_pci");

    let mut found = Vec::new();
    for a in 0x08..0x78 {
        let c = Client::new(Addr::new(a));
        if sim.run(c.quick(&mut smbus, &sim, ReadWrite::Write)).is_ok() {
            found.push(format!("{a:#04x}"));
        }
    }
    println!("smbus: quick probe found {}", found.join(" "));

    let spd = Client::new(Addr::new(0x50));
    let msg = b"pure-i2c-i801 on wasm";
    for (i, chunk) in msg.chunks(8).enumerate() {
        sim.run(spd.write_i2c_block_data(&mut smbus, &sim, (i * 8) as u8, chunk))
            .expect("write");
    }
    let mut back = [0u8; 21];
    sim.run(spd.read_i2c_block_data(&mut smbus, &sim, 0, &mut back))
        .expect("read");
    println!(
        "smbus: wrote and read back {:?} after {:?} virtual, {} register accesses",
        core::str::from_utf8(&back).unwrap_or("?"),
        sim.now().since(Instant::ZERO),
        sim.trace().len()
    );
    for (level, line) in sim
        .logs()
        .into_iter()
        .filter(|(l, _)| *l < pure_hw::Level::Debug)
    {
        println!("  [{level:?}] {line}");
    }
}
