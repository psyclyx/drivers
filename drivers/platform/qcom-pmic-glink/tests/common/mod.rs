//! Shared limits and a bounded executor.
#![allow(dead_code)]
use charger::Limits;
use core::future::Future;
use hw::time::ms;
use qcom_pmic_glink::{CellVoltage, ChargeLimits, FastLimits, Protection};
use sim::{DMA_BASE, FlatRegs, Sim};
pub(crate) type S = Sim<FlatRegs>;
pub(crate) fn sim() -> S {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
/// Every test future ends within one virtual minute.
pub(crate) fn run<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(60_000), f).expect("future hung")
}
pub(crate) const BATTERY: Protection = Protection {
    max_cell: match CellVoltage::cell(4_500_000) {
        Ok(v) => v,
        Err(_) => panic!("cell voltage"),
    },
    max_ua: 9_000_000,
    min_temperature: 0,
    max_temperature: 4500,
};
pub(crate) fn fast() -> FastLimits {
    FastLimits {
        source: Limits {
            max_uv: 10_000_000,
            max_ua: 6_000_000,
            max_uw: 50_000_000,
        },
        over_mv: 300,
        over_ma: 200,
        source_temperature: 80,
        battery: BATTERY,
        interval: ms(1000),
    }
}
pub(crate) fn charge() -> ChargeLimits {
    ChargeLimits {
        input_ua: 3_000_000,
        charge_ua: 5_000_000,
        min_float_mv: 4000,
        max_float_mv: 4500,
        cells: 2,
        fixed_mv: 9000,
        battery: BATTERY,
    }
}
