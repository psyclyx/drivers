//! The driver, the model and the simulator compiled to WebAssembly: a
//! one-shot timer programmed, fired, handled and re-armed with no
//! operating system underneath.
//!
//! ```text
//! cargo build -p halos-arm-timer-model --example arm_timer_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/arm_timer_wasm_demo.wasm
//! ```

use core::time::Duration;

use arm_timer::{ArchTimer, Config, MemFrame, Ppis, SysReg, Timer};
use arm_timer_model::{ModelConfig, TimerModel};
use hw::Instant;
use hw::wait::{self, Bound};
use sim::{DMA_BASE, Sim};

/// What the demo waits for (the driver itself never waits).
struct TimerPending;
impl hw::Label for TimerPending {
    const DEVICE: &'static str = arm_timer::DEVICE;
    fn name(&self) -> &'static str {
        "TimerPending"
    }
}

fn main() {
    let sim = Sim::new(TimerModel::new(ModelConfig::default()), DMA_BASE);
    sim.set_tracing(false);
    let ppi = Config::select_timer(false, false, &Ppis::ARM_RECOMMENDED);
    let cfg = Config::for_cpu(ppi.timer(), Some(0x411f_d071));
    let timer = ArchTimer::new(MemFrame::new(sim.mmio()), cfg).expect("attach");
    println!(
        "arch timer: {} at {} Hz, {}-bit counter, max delta {:#x}, PPI {} (INTID {})",
        if timer.timer() == Timer::Virt {
            "virtual"
        } else {
            "physical"
        },
        timer.rate(),
        timer.counter_width(),
        timer.max_delta(),
        ppi.name(),
        Config::intid(ppi, &Ppis::ARM_RECOMMENDED).unwrap()
    );
    timer.shutdown();
    timer.set_user_access();
    let div = timer.configure_evtstream();
    println!(
        "event stream divider {div}, CNTKCTL {:#x}",
        timer.regs().cntkctl().0
    );

    for period_ms in [1u64, 2, 5] {
        let t0 = sim.now();
        timer.set_next_event_ns(period_ms * 1_000_000).expect("arm");
        let fired = sim.run(wait::until(
            &sim,
            TimerPending,
            Bound::new(Duration::from_secs(1), Duration::from_micros(100)),
            || timer.is_pending().then_some(()),
        ));
        assert!(fired.is_ok());
        assert!(timer.take_irq(), "ISTATUS seen and masked");
        assert!(!sim.irq_asserted(), "level PPI dropped after the mask");
        println!(
            "  armed {period_ms} ms: fired after {:?} virtual, counter {}, {} ns since origin",
            sim.now().since(t0),
            timer.counter(),
            timer.now_ns()
        );
    }
    timer.shutdown();
    let fired = sim.with_device(|m, _| m.fired());
    println!(
        "model saw {} virtual-timer edges; shut down at {:?}",
        fired[1],
        sim.now().since(Instant::ZERO)
    );
    assert_eq!(fired[1], 3);
}
