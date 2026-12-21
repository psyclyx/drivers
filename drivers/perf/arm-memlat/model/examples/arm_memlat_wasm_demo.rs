//! A measured interval through a PMU, a governor and a DDR path.
use arm_memlat::{Cache, Config, Controller, Filter, Point, Policy, Rule, Table, bandwidth};
use arm_memlat_model::{Level, Model, ModelConfig, Port, Sink, Work, events};
use hw::time::ms;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(
        Model::new(ModelConfig {
            cycle_hz: 900_000_000,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut pmu = arm_pmu::Controller::new(Port(s.mmio()), arm_pmu::Config::CORE);
    pmu.start(&s).unwrap();
    let mut c = Controller::new(Config::periodic(events(false, 0x2a)));
    c.start(&mut pmu, &s).unwrap();
    s.advance(ms(5));
    s.with_device(|m, _| {
        Work {
            retired: 8000,
            l3: 1000,
            ..Work::default()
        }
        .emit(m, 0x2a, Level::User);
    });
    let sample = c.tick(&mut pmu, s.now()).unwrap().unwrap();
    let table = Table::new(
        Rule::CeilingMhz,
        &[
            Point {
                khz: 600_000,
                target: 512,
            },
            Point {
                khz: 1_000_000,
                target: 1024,
            },
        ],
    )
    .unwrap();
    let policy = Policy {
        latency: table,
        filter: Some(Filter::qcom(Cache::L3, false)),
        base: None,
        idle_depth: 0,
    };
    let vote = policy.evaluate(sample).unwrap();
    let mut sink = Sink::default();
    s.run(bandwidth(
        &mut sink,
        &mut (),
        &s,
        interconnect::OperatingPoints::DIRECT,
        Some(vote.target),
    ))
    .unwrap();
    assert_eq!(sink.accepted[0].peak, 1_073_741_000);
    println!(
        "{} kHz with {} instructions per miss, peak {} MiB/s",
        vote.core_khz, vote.ratio, vote.target
    );
    c.stop(&mut pmu, &s).unwrap();
    pmu.stop(&s).unwrap();
}
