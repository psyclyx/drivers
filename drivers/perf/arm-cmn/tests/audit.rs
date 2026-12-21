//! Register ordering and surprise removal on every access boundary.
use arm_cmn::{Controller, Error, Event, Kind, Selector, regs::MAP};
use arm_cmn_model::{DevicePort, Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn fixture() -> ModelConfig {
    ModelConfig::single(vec![DevicePort::new(Kind::Hnf, 0)])
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(fixture()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(100), async {
            let mut c = Controller::<_, 4, 1, 4>::new(&m, fixture().mapping());
            c.start(&s)?;
            let [miss, cycles, wp] = c.reserve_group([
                Event::all(Kind::Hnf, 1),
                Event::Cycles(None),
                Event::parse([0x7770, 0x1234, 0xff])?,
            ])?;
            let handle = c.irq_handle()?;
            s.with_device(|dev, _| {
                dev.signal(
                    0,
                    0,
                    Selector {
                        kind: Kind::Hnf,
                        event: 1,
                        occupancy: 0,
                    },
                    (1 << 47) + 4,
                );
                dev.hits(0, 0, 0, 18);
            });
            s.advance(hw::time::us(10));
            let irq = handle.take_irq()?;
            assert_eq!(c.on_irq(irq)?, 1);
            c.pause(&s)?;
            let counts = c.snapshot([miss, cycles, wp])?;
            assert_eq!(counts, [(1 << 47) + 4, 10, 18]);
            c.resume(&s)?;
            c.release(miss)?;
            c.stop(&s)?;
            s.with_device(|model, _| assert_eq!(model.live, 0));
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
