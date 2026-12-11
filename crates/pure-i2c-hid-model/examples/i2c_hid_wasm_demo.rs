//! The whole stack with no operating system underneath: `pure-i2c-hid`
//! bringing up the simulated HID-over-I2C mouse over the ideal adapter
//! `pure_i2c_model::SimI2c`, with a `pure_sim::Sim` as the clock, built
//! for `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p pure-i2c-hid-model --example i2c_hid_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/i2c_hid_wasm_demo.wasm

use pure_i2c::{Addr, Client};
use pure_i2c_hid::wire::ReportSizes;
use pure_i2c_hid::{Config, I2cHid, Input, ReportType};
use pure_i2c_hid_model::{I2cHidModel, ModelConfig, regs};
use pure_i2c_model::{SimI2c, TargetBus};
use pure_sim::{BusAddr, FlatRegs, Instant, Sim};

const ADDR: Addr = Addr::new(0x2c);

fn main() {
    // The Sim is only the clock and the executor here: the device is on
    // the I2C bus, so the Sim's own Device is an empty register file.
    let sim = Sim::new(FlatRegs::new(4), BusAddr(0));
    let mut bus =
        SimI2c::new(TargetBus::new().with(ADDR, I2cHidModel::new(ModelConfig::default())));
    let attn = |b: &mut SimI2c| {
        b.bus.tick(sim.now());
        b.bus.irq_asserted(ADDR)
    };

    let mut dev =
        I2cHid::new(Client::new(ADDR), Config::new(regs::HID_DESC)).expect("valid address");
    let desc = sim.run(dev.probe(&mut bus, &sim)).expect("probe");
    println!(
        "i2c-hid: {:04x}:{:04x} version {:#06x}, report descriptor {} bytes, max input {}",
        desc.vendor_id,
        desc.product_id,
        desc.version_id,
        desc.report_desc_length,
        desc.max_input_length
    );
    let mut rdesc = [0u8; 4096];
    let n = sim
        .run(dev.parse(&mut bus, &sim, attn, &mut rdesc))
        .expect("parse");
    let sizes = ReportSizes::scan(&rdesc[..n]).expect("report descriptor");
    for r in sizes.reports() {
        println!("  report {:?} id {:#04x}: {} bits", r.kind, r.id, r.bits);
    }
    println!(
        "reset acknowledged at {:?} virtual; buffer size {}",
        sim.now().since(Instant::ZERO),
        sizes.buffer_size()
    );
    sim.run(dev.start(&mut bus, &sim)).expect("start");

    for (dx, dy) in [(5i8, -3i8), (-1, 7), (0, 0)] {
        bus.bus
            .target_mut::<I2cHidModel>(ADDR)
            .unwrap()
            .queue_input(&[1, 0b001, dx.cast_unsigned(), dy.cast_unsigned()]);
        let mut buf = [0u8; 64];
        let input = sim
            .run(dev.poll_input(
                &mut bus,
                &sim,
                attn,
                &mut buf,
                core::time::Duration::from_millis(10),
            ))
            .expect("input report");
        if let Input::Report { .. } = input {
            let r = input.report(&buf).unwrap();
            println!(
                "  input: id {} buttons {:03b} dx {} dy {}",
                r[0],
                r[1],
                r[2].cast_signed(),
                r[3].cast_signed()
            );
        }
    }

    let mut scratch = [0u8; 16];
    sim.run(dev.set_report(
        &mut bus,
        &sim,
        ReportType::Feature,
        0x20,
        &[1, 2, 3, 4],
        &mut scratch,
    ))
    .expect("set feature");
    let mut buf = [0u8; 16];
    let n = sim
        .run(dev.get_report(&mut bus, &sim, ReportType::Feature, 0x20, &mut buf))
        .expect("get feature");
    println!("feature 0x20 round trip: {:02x?}", &buf[..n]);
    sim.run(dev.suspend(&mut bus, &sim)).expect("suspend");
    println!(
        "suspended; {} transfers, {} bus events",
        bus.transfers,
        bus.bus.events().len()
    );
    for (level, line) in sim.logs() {
        println!("  [{level:?}] {line}");
    }
}
