//! Register ordering and surprise removal on every access boundary.
use arm_pmu::{Config, Controller, Error, Event, regs::INST_RETIRED};
use arm_pmu_model::{Level, MAP, Model, ModelConfig, Port};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(cfg: Config, plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            unit: cfg.unit,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(Port(&m), cfg);
            c.start(&s)?;
            let id = c.add(Event::raw(INST_RETIRED))?;
            let irq = c.irq_handle()?;
            let count = (c.layout(id)?.mask() >> 1) + 1;
            s.with_device(|d, _| d.emit(INST_RETIRED, count, Level::User));
            c.on_irq(irq.take_irq()?)?;
            assert_eq!(c.read(id)?, count);
            c.pause(&s)?;
            c.resume(&s)?;
            c.remove(id)?;
            c.stop(&s)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for cfg in [Config::CORE, Config::DSU] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(cfg, &plan);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, MAP).count(), 0);
        assert_eq!(audit::sync(&trace, MAP).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(cfg, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
