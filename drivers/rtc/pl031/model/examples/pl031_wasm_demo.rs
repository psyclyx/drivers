//! The driver, the model and the simulator compiled to WebAssembly: probe
//! an RTC, set the time, arm an alarm, wait for it in virtual time.
//!
//! ```text
//! cargo build -p pure-pl031-model --example pl031_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/pl031_wasm_demo.wasm
//! ```

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
use core::time::Duration;

use hw::BusAddr;
use hw::wait::wait_for;
use pl031::quirks::Variant;
use pl031::{Config, DateTime, Rtc};
use pl031_model::{ModelConfig, RtcModel};
use sim::Sim;

fn show(tm: &DateTime) -> String {
    format!(
        "{:04}-{:02}-{:02} {:02}:{:02}:{:02} (weekday {}, yday {})",
        tm.year,
        tm.month,
        tm.day,
        tm.hour,
        tm.min,
        tm.sec,
        tm.weekday(),
        tm.yday()
    )
}

fn main() {
    for variant in [Variant::Arm, Variant::StV2] {
        let sim = Sim::new(
            RtcModel::new(ModelConfig {
                variant,
                ..ModelConfig::default()
            }),
            BusAddr(0x1000_0000),
        );
        sim.set_tracing(false);
        let cfg = Config::for_regs(&sim.mmio()).expect("a PL031");
        let rtc = Rtc::new(sim.mmio(), cfg).expect("attach");
        let fixed = rtc.probe();
        println!(
            "{:?} PL031 id {:#010x}: probe (weekday fix applied: {fixed}), enabled {}, range {:?}",
            rtc.variant(),
            cfg.id.0,
            rtc.is_enabled(),
            rtc.range()
        );
        println!("  reset time   {}", show(&rtc.read_time()));
        let now = DateTime {
            year: 2026,
            month: 11,
            day: 14,
            hour: 3,
            min: 46,
            sec: 7,
        };
        rtc.set_time(&now).expect("set_time");
        println!("  set to       {}", show(&rtc.read_time()));
        let at = DateTime::from_secs(now.to_secs() + 3);
        rtc.set_alarm(&at, true).expect("set_alarm");
        let a = rtc.read_alarm();
        println!(
            "  alarm at     {} enabled {} pending {}",
            show(&a.time),
            a.enabled,
            a.pending
        );
        let t0 = sim.now();
        sim.run(wait_for(
            &sim,
            Duration::from_secs(10),
            Duration::from_millis(100),
            || rtc.irq_pending().then_some(()),
        ))
        .expect("alarm fires");
        assert!(rtc.handle_irq());
        assert!(!sim.irq_asserted());
        println!(
            "  alarm fired after {:?} virtual at {}; acknowledged",
            sim.now().since(t0),
            show(&rtc.read_time())
        );
        rtc.alarm_irq_enable(false).unwrap();
    }
}
