//! Traffic injection into the Arm PMU model and an independent consumer
//! of devfreq bandwidth votes. The controller runs against real PMUv3
//! register operations, including counter rollover and access faults.
#![forbid(unsafe_code)]
use arm_pmu::regs::{
    INST_RETIRED, L2D_CACHE_REFILL, L2D_CACHE_WB, L3D_CACHE, STALL_BACKEND, STALL_BACKEND_MEM,
};
pub use arm_pmu_model::{Injection, Level, MAP, Model, ModelConfig, Port};
pub use interconnect_model::Sink;
use perf::Event;
/// Common PMU and AMU configuration for testing.
#[must_use]
pub const fn events(amu: bool, miss: u16) -> arm_memlat::Events {
    use arm_memlat::Events;
    Events {
        l2: Some(Event::Raw(L2D_CACHE_REFILL)),
        l3: Some(Event::Raw(miss)),
        stall: Some(Event::Raw(STALL_BACKEND)),
        writeback: Some(Event::Raw(L2D_CACHE_WB)),
        access: Some(Event::Raw(L3D_CACHE)),
        ..if amu { Events::AMU } else { Events::PMU }
    }
}
/// Supply a CPU workload between ticks. Cycles come from the core clock.
#[derive(Clone, Copy, Debug, Default)]
pub struct Work {
    /// Retired instruction events.
    pub retired: u64,
    /// Backend stalls.
    pub stall: u64,
    /// Memory stalls.
    pub memory: u64,
    /// L2 misses.
    pub l2: u64,
    /// Last-level misses.
    pub l3: u64,
    /// L2 writebacks.
    pub writeback: u64,
    /// Last-level accesses.
    pub access: u64,
}
impl Work {
    /// Inject a batch of events in the chosen execution level.
    pub fn emit(self, cpu: &mut Model, miss: u16, level: Level) {
        for (event, n) in [
            (INST_RETIRED, self.retired),
            (STALL_BACKEND, self.stall),
            (STALL_BACKEND_MEM, self.memory),
            (L2D_CACHE_REFILL, self.l2),
            (miss, self.l3),
            (L2D_CACHE_WB, self.writeback),
            (L3D_CACHE, self.access),
        ] {
            if n != 0 {
                cpu.emit(event, n, level);
            }
        }
    }
}
