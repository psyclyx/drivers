//! Register ordering and surprise removal on every access boundary.
use clock::Demand;
use probe::{Faulty, Removal, audit};
use qcom_cc::{
    Block, Config, Controller, Error, Inputs,
    gcc::{GCC_CAMSS_OPE_CLK, reset::GCC_CAMSS_OPE_BCR},
    regs::APCS,
};
use qcom_cc_model::{Model, Supplies};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(Block::Gcc), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut cc = Controller::new(&m, Config::new(Block::Gcc, Inputs::default()));
            let mut rails = Supplies::default();
            cc.start(&mut rails, &s).await?;
            cc.set(&mut rails, &s, GCC_CAMSS_OPE_CLK, Demand::Rate(480_000_000))
                .await?;
            cc.sync(&mut rails, &s).await?;
            cc.pulse(&s, GCC_CAMSS_OPE_BCR).await?;
            cc.stop(&mut rails, &s).await?;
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
    assert_eq!(audit::fences(&trace, APCS).count(), 0);
    assert_eq!(audit::sync(&trace, APCS).count(), 0);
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
mod display {
    //! Register ordering and surprise removal on every access boundary.
    use clock::Demand;
    use probe::{Faulty, Removal, audit};
    use qcom_cc::{
        Block, Config, Controller, Error, Inputs, dispcc::DISP_CC_MDSS_MDP_CLK, regs::FABIA,
    };
    use qcom_cc_model::{Model, Supplies};
    use sim::{DMA_BASE, Sim};

    fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
        let s = Sim::new(Model::new(Block::Dispcc), DMA_BASE);
        let m = Faulty::new(s.mmio(), plan);
        let result = s
            .run_within(hw::time::ms(1000), async {
                let mut cc = Controller::new(&m, Config::new(Block::Dispcc, Inputs::default()));
                let mut rails = Supplies::default();
                cc.start(&mut rails, &s).await?;
                cc.set(
                    &mut rails,
                    &s,
                    DISP_CC_MDSS_MDP_CLK,
                    Demand::Rate(448_000_000),
                )
                .await?;
                cc.stop(&mut rails, &s).await?;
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
        assert_eq!(audit::fences(&trace, FABIA).count(), 0);
        assert_eq!(audit::sync(&trace, FABIA).count(), 0);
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
}
mod gpu {
    //! Register ordering and surprise removal on every access boundary.
    use clock::Demand;
    use probe::{Faulty, Removal, audit};
    use qcom_cc::{
        Block, Config, Controller, Error, Inputs, Retention,
        gpucc::{GPU_CC_CX_GMU_CLK, GPU_CC_GX_GFX3D_CLK},
        regs::{FABIA, GPUCC, RCG},
    };
    use qcom_cc_model::{Model, Supplies};
    use sim::{DMA_BASE, Sim};

    fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
        let s = Sim::new(Model::new(Block::Gpucc), DMA_BASE);
        s.with_device(|m, _| m.latency(hw::time::us(2)));
        let m = Faulty::new(s.mmio(), plan);
        let result = s
            .run_within(hw::time::ms(1000), async {
                let inputs = Inputs {
                    gpu_gpll0_div: 300_000_000,
                    ..Inputs::default()
                };
                let mut cc = Controller::new(&m, Config::new(Block::Gpucc, inputs));
                let mut rails = Supplies::default();
                cc.start(&mut rails, &s).await?;
                cc.sync(&mut rails, &s).await?;
                cc.set(&mut rails, &s, GPU_CC_CX_GMU_CLK, Demand::Rate(200_000_000))
                    .await?;
                for hz in [253_000_000, 875_000_000, 355_000_000] {
                    cc.set(&mut rails, &s, GPU_CC_GX_GFX3D_CLK, Demand::Rate(hz))
                        .await?;
                }
                cc.set_retention(&s, GPU_CC_GX_GFX3D_CLK, Retention::ON)
                    .await?;
                cc.pulse(&s, 0).await?;
                cc.stop(&mut rails, &s).await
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
        for map in [FABIA, RCG, GPUCC] {
            assert_eq!(audit::fences(&trace, map).count(), 0);
            assert_eq!(audit::sync(&trace, map).count(), 0);
        }
        println!("gpu {} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(&removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
