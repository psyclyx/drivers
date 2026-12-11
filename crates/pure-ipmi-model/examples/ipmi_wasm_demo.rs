//! The whole stack with no operating system underneath: `pure-ipmi`
//! talking to the BMC model through a KCS and a BT interface in
//! `pure-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively; it is ordinary Rust).
//!
//!     cargo build -p pure-ipmi-model --example ipmi_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ipmi_wasm_demo.wasm

use pure_ipmi::ctrl::{Config, Interface};
use pure_ipmi::wire::Request;
use pure_ipmi_model::{BtModel, KcsModel, ModelConfig};
use pure_sim::{BusAddr, Instant, Sim};

fn main() {
    // KCS, as at ISA 0xca2/0xca3.
    let sim = Sim::new(KcsModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
    let mut kcs = Interface::kcs(sim.mmio(), Config::isa_kcs()).expect("kcs present");
    let id = sim.run(kcs.detect(&sim)).expect("kcs Get Device ID");
    println!(
        "kcs: device id {:#04x} rev {} fw {}.{} IPMI {}.{} mfg {:#08x} product {:#06x} support {:?} after {:?} virtual, {} register accesses",
        id.device_id,
        id.revision(),
        id.firmware_major(),
        id.firmware_minor(),
        id.ipmi_major(),
        id.ipmi_minor(),
        id.manufacturer_id,
        id.product_id,
        id.additional_device_support,
        sim.now().since(Instant::ZERO),
        sim.trace().len()
    );
    let mut buf = [0u8; 16];
    let self_test = sim
        .run(kcs.command(&sim, &Request::GET_SELF_TEST_RESULTS, &mut buf))
        .expect("self test");
    println!("kcs: self test {self_test:02x?}");
    let r = sim.run(kcs.command(&sim, &Request::new(0x06, 0x99), &mut buf));
    println!("kcs: unknown command -> {}", r.expect_err("rejected"));

    // BT, as at ISA 0xe4..0xe6.
    let sim = Sim::new(BtModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
    let mut bt = Interface::bt(sim.mmio(), Config::isa_bt()).expect("bt present");
    bt.reset_flags();
    let caps = sim.run(bt.read_bt_capabilities(&sim)).expect("bt caps");
    println!(
        "bt: capabilities {caps:?} -> req2rsp {} us, {} retries",
        bt.sm().req2rsp_us(),
        bt.sm().retries()
    );
    let id2 = sim.run(bt.get_device_id(&sim)).expect("bt Get Device ID");
    println!(
        "bt: same BMC: {} (seq now {})",
        if id2 == id { "yes" } else { "no" },
        bt.sm().seq()
    );
    for (level, line) in sim.logs() {
        println!("  [{level:?}] {line}");
    }
}
