//! Timed performance counter and traffic fixtures.
use arm_memlat::{
    Cache, Config, Controller, Decrease, Filter, Point, Policy, Rule, Sample, Stall, Table,
};
use arm_memlat_model::{Level, Model, ModelConfig, Port, Work, events};
use hw::time::ms;
use sim::{DMA_BASE, Sim};
pub(crate) fn world(hz: u32) -> Sim<Model> {
    Sim::new(
        Model::new(ModelConfig {
            cycle_hz: hz,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}
pub(crate) fn policy(google: bool, cache: Cache, table: Table<'_>) -> Policy<'_> {
    let mut filter = Filter::qcom(cache, false);
    if google {
        filter.stall = Stall::Memory;
    }
    filter.floor = 2000;
    Policy {
        latency: table,
        filter: Some(filter),
        base: None,
        idle_depth: 2,
    }
}
pub(crate) fn interval(google: bool, hz: u32, work: Work) -> Sample {
    let s = world(hz);
    let mut pmu = arm_pmu::Controller::new(Port(s.mmio()), arm_pmu::Config::CORE);
    pmu.start(&s).unwrap();
    let miss = if google { 0xa2 } else { 0x2a };
    let mut c = Controller::new(Config {
        decrease: if google {
            Decrease::Restart
        } else {
            Decrease::Wrap
        },
        ..Config::periodic(events(google, miss))
    });
    c.start(&mut pmu, &s).unwrap();
    s.advance(ms(1));
    s.with_device(|d, _| work.emit(d, miss, Level::User));
    let sample = c.poll(&mut pmu, s.now()).unwrap().unwrap();
    c.stop(&mut pmu, &s).unwrap();
    assert_eq!(pmu.used(), 0);
    pmu.stop(&s).unwrap();
    sample
}
pub(crate) fn traffic() -> Work {
    Work {
        retired: 10_000,
        l3: 999,
        l2: 2000,
        memory: 400_000,
        stall: 450_000,
        access: 500,
        writeback: 400,
    }
}
pub(crate) fn curve(rule: Rule) -> Table<'static> {
    Table::new(
        rule,
        &[
            Point {
                khz: 400_080,
                target: 500_000,
            },
            Point {
                khz: 800_080,
                target: 1_000_000,
            },
            Point {
                khz: 1_200_080,
                target: 1_500_000,
            },
        ],
    )
    .unwrap()
}
