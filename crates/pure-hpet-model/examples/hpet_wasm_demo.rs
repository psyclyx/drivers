//! The whole stack with no operating system underneath: `pure-hpet`
//! driving the HPET model through `pure-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p pure-hpet-model --example hpet_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/hpet_wasm_demo.wasm

use core::time::Duration;

use pure_hpet::{Config, Controller, Route, Trigger};
use pure_hpet_model::{HpetModel, ModelConfig};
use pure_sim::{BusAddr, Hal, Sim};

fn main() {
    let sim = Sim::new(HpetModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let mut hpet = Controller::new(sim.mmio(), Config::default_x86()).expect("attach");
    let caps = *hpet.caps();
    println!(
        "attached: rev {} vendor {:#06x} {} timers, 64-bit {}, legacy {}, period {} fs = {} Hz",
        caps.revision,
        caps.vendor,
        caps.timers,
        caps.counter_64bit,
        caps.legacy_routing,
        caps.period_fs,
        hpet.frequency_hz()
    );
    sim.run(hpet.enable(&sim)).expect("enable");
    println!(
        "enabled at {:?} virtual; legacy routing {}",
        sim.now(),
        hpet.legacy_routing()
    );

    let c0 = hpet.read_counter();
    sim.run(sim.sleep(Duration::from_millis(10)));
    let c1 = hpet.read_counter();
    println!(
        "counter advanced {} ticks in 10 ms ({} ns)",
        c1.wrapping_sub(c0),
        hpet.ticks_to_ns(u64::from(c1.wrapping_sub(c0)))
    );

    let mut t0 = hpet.timer(0, sim.mmio()).expect("timer 0");
    t0.set_trigger(Trigger::Level);
    t0.set_state_oneshot();
    let delta = hpet.ns_to_ticks(1_000_000) as u32;
    t0.set_next_event(delta).expect("one-shot armed");
    sim.run(sim.sleep(Duration::from_millis(2)));
    println!(
        "one-shot 1 ms: status pending {} (fired {})",
        t0.is_pending(),
        sim.with_device(|m, _| m.fired(0))
    );
    t0.ack();

    let mut t1 = hpet.timer(1, sim.mmio()).expect("timer 1");
    t1.set_route(Route::IoApic(8)).expect("route");
    t1.set_trigger(Trigger::Level);
    let d = sim
        .run(t1.set_state_periodic(&sim, 1_000_000))
        .expect("periodic");
    sim.run(sim.sleep(Duration::from_millis(5)));
    println!(
        "periodic 1 kHz on timer 1: delta {d} ticks, fired {} times in 5 ms, vectors {:?}",
        sim.with_device(|m, _| m.fired(1)),
        sim.asserted_vectors()
    );
    t1.shutdown();
    t0.shutdown();
    hpet.disable();
    println!(
        "disabled: counter running {}",
        sim.with_device(|m, _| m.running())
    );
}
