//! Register ordering and surprise removal on every access boundary.
use arm_sysreg_model::Port;
use coresight::TraceId;
use coresight_etm::{
    Config, Context, Controller, Error, Filter, Match, Memory, Range, Scope, System,
};
use coresight_etm_model::{AUDIT, CPU, Model, ModelConfig};
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(system: bool, plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(if system {
            let mut cfg = ModelConfig::ete();
            cfg.id[4] = 0;
            cfg.id[5] = 0;
            cfg
        } else {
            ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let cpu = Port(m.window(CPU));
            if system {
                let mut c = Controller::new(System::new(cpu), Config::new(None, Scope::User));
                c.start(&s).await?;
                c.stop(&s).await?;
            } else {
                let cfg = Config {
                    request_power: true,
                    filter: Filter::Ranges(&[Range {
                        start: 0x1000,
                        end: 0x2000,
                        context: Match::Context(0),
                        exclude: false,
                    }]),
                    contexts: &[Context {
                        value: u64::MAX,
                        ignore: 0xff,
                    }],
                    ..Config::exynos(TraceId::new(10).unwrap(), Scope::Both)
                };
                let mut c = Controller::new(Memory::new(&m, cpu), cfg);
                c.start(&s).await?;
                c.suspend(&s).await?;
                c.stop(&s).await?;
            }
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for system in [false, true] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(system, &plan);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, &AUDIT).count(), 0);
        assert_eq!(audit::sync(&trace, &AUDIT).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(system, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
