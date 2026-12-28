//! Register ordering and surprise removal at every access, on each canoe
//! controller.
use clock::Demand;
use probe::{Faulty, Removal, audit};
use qcom_cc::{
    Block, Config, Controller, Error, Inputs,
    canoe::{cambistmclkcc, camcc, dispcc, dispcc_mx, evacc, gcc, gpucc, tcsrcc, videocc},
    regs::{BRANCH, RCG, RIVIAN, TAYCAN, WORD},
    tree::Kind,
};
use qcom_cc_model::{Model, Supplies};
use sim::{DMA_BASE, Sim};

const INPUTS: Inputs = Inputs {
    byte: 187_500_000,
    usb_pipe: 312_500_000,
    ..Inputs::NONE
};
const GATE: Demand = Demand::Gate;
fn script(block: Block) -> &'static [(u16, Demand)] {
    match block {
        Block::CanoeGcc => &[
            (gcc::GCC_UFS_PHY_AXI_CLK, Demand::Rate(100_000_000)),
            (gcc::GCC_UFS_PHY_AXI_CLK, Demand::Rate(201_500_000)),
            (gcc::GCC_USB3_PRIM_PHY_PIPE_CLK, GATE),
        ],
        Block::CanoeTcsrcc => &[(tcsrcc::TCSR_UFS_CLKREF_EN, GATE)],
        Block::CanoeDispcc => &[
            (
                dispcc::DISP_CC_MDSS_BYTE0_INTF_CLK,
                Demand::Rate(93_750_000),
            ),
            (dispcc::DISP_CC_MDSS_ESC0_CLK, GATE),
        ],
        Block::CanoeDispccMx => &[(dispcc_mx::DISP_CC_OSC_CLK, Demand::Rate(38_400_000))],
        Block::CanoeGpucc => &[
            (gpucc::GPU_CC_CX_GMU_CLK, Demand::Rate(475_000_000)),
            (gpucc::GPU_CC_CX_GMU_CLK, Demand::Rate(700_000_000)),
        ],
        Block::CanoeVideocc => &[
            (
                videocc::VIDEO_CC_MVS0_FREERUN_CLK,
                Demand::Rate(240_000_000),
            ),
            (
                videocc::VIDEO_CC_MVS0_FREERUN_CLK,
                Demand::Rate(338_000_000),
            ),
        ],
        Block::CanoeCamcc => &[
            (camcc::CAM_CC_ICP_0_CLK, Demand::Rate(500_000_000)),
            (camcc::CAM_CC_ICP_0_CLK, Demand::Rate(600_000_000)),
        ],
        Block::CanoeCambistmclkcc => &[
            (
                cambistmclkcc::CAM_BIST_MCLK_CC_MCLK0_CLK,
                Demand::Rate(24_000_000),
            ),
            (cambistmclkcc::CAM_BIST_MCLK_CC_MCLK0_CLK, Demand::Off),
        ],
        Block::CanoeEvacc => &[(evacc::EVA_CC_MVS0_FREERUN_CLK, GATE)],
        _ => unreachable!(),
    }
}
fn run(block: Block, plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(block), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut cc = Controller::new(&m, Config::new(block, INPUTS));
            let mut rails = Supplies::default();
            cc.start(&mut rails, &s).await?;
            cc.sync(&mut rails, &s).await?;
            if block == Block::CanoeDispcc {
                let root = dispcc::DISP_CC_MDSS_BYTE0_CLK_SRC;
                cc.select(&mut rails, &s, root, 2).await?;
            }
            for &(id, demand) in script(block) {
                cc.set(&mut rails, &s, id, demand).await?;
                if demand != Demand::Off && matches!(block.clock(id)?.kind, Kind::Branch(_)) {
                    assert!(cc.enabled(id)?);
                }
            }
            if !block.resets().is_empty() {
                cc.pulse(&s, 0).await?;
            }
            cc.stop(&mut rails, &s).await
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let mut total = 0;
    for block in Block::CANOE {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(block, &plan);
        r.unwrap_or_else(|e| panic!("{block:?} {e:?}"));
        let trace = s.records();
        for map in [TAYCAN, RIVIAN, RCG, BRANCH, WORD] {
            assert_eq!(audit::fences(&trace, map).count(), 0);
            assert_eq!(audit::sync(&trace, map).count(), 0);
        }
        println!("{block:?} {} accesses", plan.accesses());
        total += plan.accesses();
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(block, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "{block:?} k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "{block:?} k={k}"),
            }
        }
    }
    println!("{total} accesses");
}
