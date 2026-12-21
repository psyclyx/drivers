//! Register ordering and surprise removal on every access boundary.
use exynos_cmu::{
    Bank, Cmu, Config, Controller, Demand, Error, Provider,
    id::{ATCLK, CIS_CLK0, GATE_DFTMUX_CMU_CIS_CLK0 as GATE},
    regs::{CMU, ETR_SFR},
};
use exynos_cmu_model::{Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, primary: Cmu) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            primary,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let windows = [Bank::new(primary, m, primary.bytes())?];
            let mut c = Controller::new(&windows, Config::LINUX)?;
            c.start(&s)?;
            if primary == Cmu::EtrSfr {
                c.request(&mut (), &s, ATCLK, Demand::Gate).await?;
                c.request(&mut (), &s, ATCLK, Demand::Off).await?;
                return c.stop(&s);
            }
            c.set_parent(&s, CIS_CLK0, 3).await?;
            c.request(&mut (), &s, CIS_CLK0, Demand::Rate(25_000_000))
                .await?;
            c.request(&mut (), &s, GATE, Demand::Gate).await?;
            c.rate(CIS_CLK0)?;
            c.channel(GATE)?;
            c.request(&mut (), &s, GATE, Demand::Off).await?;
            c.request(&mut (), &s, CIS_CLK0, Demand::Off).await?;
            c.stop(&s)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    sweep(Cmu::Top, CMU);
    sweep(Cmu::EtrSfr, ETR_SFR);
}
fn sweep(primary: Cmu, map: hw::RegMap) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, primary);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map).count(), 0);
    assert_eq!(audit::sync(&trace, map).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{primary:?} {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, primary).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
