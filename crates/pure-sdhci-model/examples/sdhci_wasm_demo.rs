//! The whole stack with no operating system underneath: `pure-sdhci`
//! bringing up an SD card and an eMMC device behind the model through
//! `pure-sim`, writing and reading blocks, and surviving an injected CRC
//! error. Builds for `wasm32-wasip1` and runs under wasmtime (or natively;
//! it is ordinary Rust).
//!
//!     cargo build -p pure-sdhci-model --example sdhci_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/sdhci_wasm_demo.wasm

use pure_sdhci::card::{self, Card};
use pure_sdhci::quirks::PciIdentity;
use pure_sdhci::{Config, Controller, HostCaps, PciId, Segment};
use pure_sdhci_model::{CardConfig, Fault, FaultRule, ModelConfig, SdhciModel};
use pure_sim::{BusAddr, DmaBuffer, Sim};

type S = Sim<SdhciModel>;

fn up(model: ModelConfig, emmc: bool) -> (S, Controller<S>, Card) {
    let sim = Sim::new(SdhciModel::new(model), BusAddr(0x1000_0000));
    let mut cfg = Config::for_identity(&PciIdentity::from_id(PciId::new(0x1b36, 0x0007)))
        .expect("class row")
        .expect("standard interface");
    if emmc {
        cfg.board.caps |= HostCaps::BIT_DATA_8 | HostCaps::NONREMOVABLE;
    }
    let table = sim.alloc(4096, 4096);
    let mut ctrl = Controller::new(sim.mmio(), Some(table), cfg).expect("attach");
    sim.run(ctrl.add_host(&sim)).expect("add_host");
    let mut scratch = sim.alloc(512, 512);
    let c = if emmc {
        sim.run(card::mmc::attach(&mut ctrl, &sim, &mut scratch))
    } else {
        sim.run(card::sd::attach(&mut ctrl, &sim, &mut scratch))
    }
    .expect("card");
    (sim, ctrl, c)
}

fn exercise(name: &str, sim: &S, ctrl: &mut Controller<S>, c: &Card) {
    println!(
        "  {name}: {:?} {:?}, {} sectors, {:?} {:?} at {} Hz, \"{}\"",
        c.kind,
        if c.blockaddr { "block" } else { "byte" },
        c.sectors,
        c.timing,
        c.bus_width,
        ctrl.actual_clock(),
        c.cid.name()
    );
    let mut w = sim.alloc(16 * 512, 4096);
    let pattern: Vec<u8> = (0..w.len()).map(|i| (i * 7 + 3) as u8).collect();
    w.write_bytes(0, &pattern);
    let ws = [Segment::new(w.bus_addr(), 16 * 512)];
    sim.run(card::io::write(ctrl, sim, c, 128, 16, &ws))
        .expect("write");
    let r = sim.alloc(16 * 512, 4096);
    let rs = [Segment::new(r.bus_addr(), 16 * 512)];
    sim.run(card::io::read(ctrl, sim, c, 128, 16, &rs))
        .expect("read");
    let mut got = vec![0; r.len()];
    r.read_bytes(0, &mut got);
    assert_eq!(got, pattern);
    println!("  {name}: 16 sectors written and read back intact");

    sim.with_device(|d, _| {
        d.inject(FaultRule {
            fault: Fault::DataCrc,
            opcode: Some(18),
            times: 1,
        });
    });
    let e = sim
        .run(card::io::read(ctrl, sim, c, 128, 16, &rs))
        .expect_err("injected CRC");
    sim.run(card::io::read(ctrl, sim, c, 128, 16, &rs))
        .expect("read after recovery");
    println!("  {name}: injected fault -> {e}, then the retry succeeds");
}

fn main() {
    println!("pure-sdhci over pure-sim:");
    let (sim, mut ctrl, c) = up(ModelConfig::default(), false);
    exercise("SDHC", &sim, &mut ctrl, &c);
    let (sim, mut ctrl, c) = up(
        ModelConfig::default().with_card(CardConfig::mmc(1 << 15)),
        true,
    );
    exercise("eMMC", &sim, &mut ctrl, &c);
    println!("virtual time used: {:?}", sim.now());
}
