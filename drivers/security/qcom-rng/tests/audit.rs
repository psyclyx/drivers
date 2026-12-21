//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_rng::{Config, Controller, Error, regs::PRNG};
use qcom_rng_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            restricted: false,
            control: 0,
            lfsr: 0x1111,
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m, Config::MSM);
            c.start(&s)?;
            s.with_device(|d, _| d.supply(hw::Instant::ZERO, &[1, u32::MAX, 3, 4, 5, 6]));
            c.try_read(&mut [0; 8])?;
            c.read(&s, &mut [0; 8]).await?;
            c.fill(&s, &mut [0; 5]).await?;
            c.stop(&s)?;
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
    assert_eq!(audit::fences(&trace, PRNG).count(), 0);
    assert_eq!(audit::sync(&trace, PRNG).count(), 0);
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
