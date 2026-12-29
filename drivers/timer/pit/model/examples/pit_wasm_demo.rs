//! The whole stack with no operating system underneath: `halos-pit` driving
//! the 8254 model through `halos-sim`, built for `wasm32-wasip1` and run
//! under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-pit-model --example pit_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/pit_wasm_demo.wasm

use core::time::Duration;

use pit::wire::calibrate::{PitSamples, pit_calibrate_tsc};
use pit::wire::{ClocksourceState, ticks_to_ns};
use pit::{Channel, Config, Controller};
use pit_model::{ModelConfig, PitModel};
use sim::{BusAddr, Sim};

fn main() {
    let sim = Sim::new(PitModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let pit = Controller::new(sim.mmio(), Config::pc());
    let first = sim
        .run(pit.verify_counting(&sim, Channel::Ch0))
        .expect("the chip counts");
    let status = pit.read_back(Channel::Ch0).expect("8254");
    println!(
        "firmware left channel 0 in {:?} (OUT {}), count {first:#06x}",
        status.mode, status.out
    );

    let latch = pit.set_periodic(100).expect("100 Hz");
    println!(
        "set_periodic(100): latch {latch} ticks = {} ns",
        ticks_to_ns(u64::from(latch))
    );
    let mut cs = ClocksourceState::new();
    for jifs in 0..5u32 {
        sim.run(sim.sleep(Duration::from_millis(3)));
        let count = pit.read_count(Channel::Ch0);
        let r = cs.read(count, jifs, latch);
        println!(
            "  t={:?}: count {count:5} -> clocksource {}",
            sim.now(),
            r.value
        );
    }

    pit.set_oneshot();
    pit.set_next_event(0x7fff).expect("in bounds");
    sim.run(sim.sleep(Duration::from_millis(1)));
    println!(
        "one-shot 0x7fff: count after 1 ms {:#06x}, OUT {}",
        pit.read_count(Channel::Ch0),
        sim.with_device(|m, cx| m.out(cx.now(), Channel::Ch0))
    );

    // pit_calibrate_tsc against a fake 1 GHz TSC (virtual nanoseconds).
    sim.with_device(|m, cx| m.set_gate2(cx.now(), true));
    let latch2 = pit.channel2_oneshot_ms(10).expect("10 ms fits");
    let tsc = || sim.now().as_nanos();
    let mut s = PitSamples::start(tsc());
    while !sim.with_device(|m, cx| m.out(cx.now(), Channel::Ch2)) {
        sim.run(sim.sleep(Duration::from_micros(5)));
        s.sample(tsc());
    }
    println!(
        "channel 2 one-shot {latch2}: OUT high after {} reads; TSC {:?} kHz",
        s.reads,
        pit_calibrate_tsc(&s, 10, 100)
    );
    pit.disable();
    println!(
        "disabled: channel 0 {:?} reload {}",
        sim.with_device(|m, _| m.mode(Channel::Ch0)),
        sim.with_device(|m, _| m.reload(Channel::Ch0))
    );
}
