//! Register ordering and surprise removal on every access boundary.
use hw::{Reg, Window};
use probe::{Faulty, Removal, audit};
use qcom_dcc::{Bus, Controller, Counters, Error, List, Source, regs};
use qcom_dcc_model::{Model, ModelConfig, RAM};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, extended: bool) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            extended,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            s.with_device(|d, _| {
                d.counter(Bus::Ahb, 0x1104, 88);
                d.counter(Bus::Ahb, 0x1108, u32::MAX);
                d.counter(Bus::Apb, 0x2210, 3);
            });
            let cfg = s.with_device(|d, _| d.config().host());
            let one = [Counters::new(Bus::Ahb, 0x1100, 16)?.read(Reg::new(4), 2)?];
            let two = [Counters::new(Bus::Apb, 0x2210, 4)?.read(Reg::new(0), 1)?];
            let lists = [List::new(5, &one)?, List::new(3, &two)?];
            let mut c = Controller::new(&m, Window::new(&m, RAM), &lists, cfg)?;
            c.start(&s).await?;
            let mut values = [0; 3];
            c.capture(&s, Source::Software, &mut values).await?;
            assert_eq!(values, [88, u32::MAX, 3]);
            c.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for extended in [false, true] {
        let map = if extended {
            regs::extended::MAP
        } else {
            regs::compact::MAP
        };
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(&plan, extended);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(&removal, extended).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
