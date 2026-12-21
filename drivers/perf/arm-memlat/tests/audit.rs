//! Register ordering and surprise removal on every access boundary.
use arm_memlat::{Cache, Config, Controller, Error, Filter, Point, Policy, Rule, Table, bandwidth};
use arm_memlat_model::{Level, MAP, Model, Port, Sink, Work, events};
use hw::time::us;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(Config::periodic(events(true, 0xa2)));
            let mut pmu = arm_pmu::Controller::new(Port(&m), arm_pmu::Config::CORE);
            pmu.start(&s).map_err(|e| {
                assert_eq!(e, arm_pmu::Error::Gone);
                Error::Gone
            })?;
            c.start(&mut pmu, &s)?;
            s.advance(us(100));
            s.with_device(|m, _| {
                Work {
                    retired: 80,
                    l3: 40,
                    memory: 10,
                    ..Work::default()
                }
                .emit(m, 0xa2, Level::Kernel);
            });
            let sample = c.tick(&mut pmu, s.now())?.unwrap();
            let table = Table::new(
                Rule::FloorKhz,
                &[Point {
                    khz: 1_000,
                    target: 10,
                }],
            )?;
            let filter = Filter {
                stall: arm_memlat::Stall::Memory,
                ..Filter::qcom(Cache::L3, false)
            };
            let p = Policy {
                latency: table,
                filter: Some(filter),
                base: None,
                idle_depth: 2,
            };
            let target = p.evaluate(sample)?.target;
            let mut sink = Sink::default();
            bandwidth(
                &mut sink,
                &mut (),
                &s,
                interconnect::OperatingPoints::DIRECT,
                Some(target),
            )
            .await?;
            assert_eq!(sink.accepted[0].peak, 10_485_000);
            c.idle(&mut pmu, &s, 2)?;
            c.wake(&mut pmu, &s, true)?;
            c.stop(&mut pmu, &s)?;
            pmu.stop(&s).map_err(|e| {
                assert_eq!(e, arm_pmu::Error::Gone);
                Error::Gone
            })?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
