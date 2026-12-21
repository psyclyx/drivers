//! Register ordering and surprise removal on every access boundary.
use exynos_itmon::{
    Config, Controller, Detection, Direction, Error, Group, Settings, Timeout, regs::MAP,
};
use exynos_itmon_model::{Injection, Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const G: Group = Group::Nocl1aConfig;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            freeze: true,
            ..ModelConfig::new(G)
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let cfg = Config {
            freeze: true,
            detection: Some(Detection {
                start: 0,
                end: 0x1234_5678_abcd,
            }),
            ..Config::linux(G)
        };
        let mut c = Controller::new(m, cfg);
        c.configure(&s, true)?;
        c.start(&s)?;
        c.set(
            &s,
            2,
            Settings {
                report: true,
                protocol: 3,
                address: true,
                timeout: Some(Timeout {
                    ticks: 333,
                    freeze: true,
                }),
            },
        )?;
        s.with_device(|d, _| {
            d.inject(Injection::Record([
                0x008d_0006,
                123,
                0,
                u32::MAX,
                0,
                0,
                u32::MAX,
            ]));
            d.capture(1, Direction::Write, 7, [u32::MAX; 7]);
        });
        c.take_irq()?;
        c.frozen(1, Direction::Write, 7)?;
        c.suspend(&s)?;
        s.with_device(|d, _| d.inject(Injection::Reset));
        c.resume(&s)?;
        c.stop(&s)?;
        Ok(())
    })();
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
