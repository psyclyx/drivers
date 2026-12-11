//! The whole stack with no operating system underneath: `pure-rtc-cmos`
//! driving the MC146818 model through `pure-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p pure-rtc-cmos-model --example rtc_cmos_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/rtc_cmos_wasm_demo.wasm

use core::time::Duration;

use pure_rtc_cmos::{Config, Controller, RtcTime};
use pure_rtc_cmos_model::{ModelConfig, RtcModel};
use pure_sim::{BusAddr, Sim};

fn main() {
    let sim = Sim::new(RtcModel::new(ModelConfig::default()), BusAddr(0x1000));
    sim.set_tracing(false);
    let mut rtc = Controller::new(sim.mmio(), Config::default_pc()).expect("attach");
    println!(
        "attached: VRT {} encoding {:?} century reg {:?}",
        rtc.is_valid(),
        rtc.encoding(),
        rtc.config().century_reg
    );
    sim.run(rtc.does_rtc_work(&sim)).expect("rtc works");
    let now = sim.run(rtc.read_time(&sim)).expect("read_time");
    println!(
        "time: {:04}-{:02}-{:02} {:02}:{:02}:{:02} (unix {})",
        now.full_year(),
        now.month(),
        now.mday,
        now.hour,
        now.min,
        now.sec,
        now.to_time64()
    );
    let alarm = RtcTime::from_time64(now.to_time64() + 3);
    sim.run(rtc.set_alarm(&sim, &alarm, true))
        .expect("set_alarm");
    let back = sim.run(rtc.read_alarm(&sim)).expect("read_alarm");
    println!("alarm set for +3 s: {back:?}");
    let mut fired = None;
    for _ in 0..50 {
        sim.advance(Duration::from_millis(100));
        if sim.irq_asserted() {
            fired = Some(rtc.handle_irq());
            break;
        }
    }
    println!(
        "alarm fired after {:?} virtual: {fired:?}",
        sim.now().since(pure_sim::Instant::ZERO)
    );
    assert!(fired.is_some_and(|s| s.alarm));
    rtc.nvram_write(1, 0xa5).expect("nvram write");
    println!("nvram[1] = {:#04x}", rtc.nvram_read(1).expect("nvram read"));
    let later = sim.run(rtc.read_time(&sim)).expect("read_time");
    println!(
        "time now unix {} (+{} s)",
        later.to_time64(),
        later.to_time64() - now.to_time64()
    );
    println!("ok");
}
