//! The canoe controllers: tables, the Taycan, Rivian and Pongo PLLs, muxes,
//! display ratios and recovery.
use clock::Demand;
use core::{
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
};
use hw::time::us;
use qcom_cc::{
    Block, Config, Controller, Edit, Error, Fault, Inputs, Invalid, Rail, State, Unsupported, Wait,
    canoe::{cambistmclkcc, camcc, dispcc, dispcc_mx, evacc, gcc, gpucc, tcsrcc, videocc},
    tree::{Kind, Layout, Mode},
};
use qcom_cc_model::{Model, Stall, Supplies};
use sim::{DMA_BASE, Sim, SimMmio};
type World = Sim<Model>;
type Cc = Controller<SimMmio<Model>>;
/// Every PHY and foreign PLL these controllers can take.
const INPUTS: Inputs = Inputs {
    sleep: 32_000,
    gpu_gpll0: 600_000_000,
    gpu_gpll0_div: 300_000_000,
    dsi: 480_000_000,
    byte: 187_500_000,
    dsi1: 240_000_000,
    byte1: 150_000_000,
    disp_pll2: 37_472_000,
    dp_link: [810_000_000, 540_000_000, 270_000_000, 162_000_000],
    dp_vco: [675_000_000; 4],
    pcie_pipe: 250_000_000,
    ufs_rx: [300_000_000; 2],
    ufs_tx: 300_000_000,
    usb_pipe: 312_500_000,
    ..Inputs::NONE
};
fn attach(s: &World, block: Block) -> Cc {
    Controller::new(s.mmio(), Config::new(block, INPUTS))
}
fn running(block: Block) -> (World, Cc, Supplies) {
    let s = Sim::new(Model::new(block), DMA_BASE);
    let mut cc = attach(&s, block);
    let mut rails = Supplies::default();
    s.run(cc.start(&mut rails, &s)).unwrap();
    s.run(cc.sync(&mut rails, &s)).unwrap();
    (s, cc, rails)
}
fn dark(rails: &Supplies) {
    assert_eq!((rails.levels, rails.media, rails.gx), ([0; 2], [0; 2], 0));
}
fn alive(s: &World) {
    s.with_device(|m, _| assert_eq!(m.dead, [] as [usize; 0]));
}
fn word(s: &World, at: usize) -> u32 {
    s.with_device(|m, _| m.word(at))
}
/// Drop a future at its wait number `k`.
async fn cut<F: Future>(k: usize, f: F) -> Option<F::Output> {
    let mut f = pin!(f);
    let mut left = k;
    poll_fn(move |cx| match f.as_mut().poll(cx) {
        Poll::Ready(v) => Poll::Ready(Some(v)),
        Poll::Pending if left == 0 => Poll::Ready(None),
        Poll::Pending => {
            left -= 1;
            Poll::Pending
        }
    })
    .await
}
/// Counted from the compiled vendor sources, not from these tables.
#[test]
fn counts() {
    // PLLs, post-dividers, roots, muxes, dividers, gates, rates, resets,
    // probe writes, clocks of the resource manager.
    for (block, want) in Block::CANOE.into_iter().zip([
        [5, 1, 46, 5, 2, 108, 437, 37, 14, 0],
        [0, 0, 0, 0, 0, 4, 0, 0, 0, 0],
        [2, 0, 27, 0, 7, 48, 25, 3, 5, 2],
        [1, 0, 1, 0, 0, 1, 1, 0, 0, 0],
        [1, 1, 2, 0, 1, 13, 14, 7, 5, 0],
        [4, 0, 6, 0, 0, 14, 30, 10, 10, 0],
        [8, 10, 27, 0, 0, 68, 81, 8, 6, 13],
        [1, 0, 8, 0, 0, 8, 24, 0, 1, 0],
        [1, 0, 3, 0, 2, 6, 7, 4, 6, 0],
    ]) {
        let mut n = [0; 10];
        n[7] = block.resets().len();
        n[8] = block.probe().len();
        for (i, d) in block.clocks().iter().enumerate() {
            assert_eq!(usize::from(d.id), i);
            assert_eq!(block.clock(d.id).is_err(), d.kind == Kind::Unused);
            n[9] += usize::from(block.managed(d.id));
            let parent = |id: u16| assert!(block.clock(id).is_ok(), "{}", d.name);
            match d.kind {
                Kind::Unused => (),
                Kind::Pll(p) => {
                    assert!(p.layout.evo());
                    n[0] += 1;
                }
                Kind::Post(p) => {
                    parent(p.parent);
                    n[1] += 1;
                }
                Kind::Root(r) => {
                    n[2] += 1;
                    n[6] += r.rates.len();
                    assert_eq!(r.rates.is_empty(), r.mode != Mode::Table);
                    for f in r.rates {
                        r.parent(f.sel).unwrap();
                        r.counters(*f, 1, 2).unwrap();
                        assert!(d.limits.select(f.hz).is_some(), "{} {}", d.name, f.hz);
                    }
                    assert!(r.rates.windows(2).all(|w| w[0].hz < w[1].hz), "{}", d.name);
                }
                Kind::Mux(_) => n[3] += 1,
                Kind::Divider(v) => {
                    parent(v.parent);
                    n[4] += 1;
                }
                Kind::Branch(g) => {
                    if let Some(id) = g.parent {
                        parent(id);
                    }
                    n[5] += 1;
                }
            }
        }
        assert_eq!(n, want, "{block:?}");
    }
}
/// Every table rate reaches the hardware on a live source, through each
/// gate below the root.
#[test]
fn all_rates() {
    let mut seen = 0;
    for block in Block::CANOE {
        let (s, mut cc, mut rails) = running(block);
        for d in block.clocks() {
            let Kind::Root(r) = d.kind else { continue };
            if block.managed(d.id) {
                let e = s.run(cc.set(&mut rails, &s, d.id, Demand::Rate(19_200_000)));
                assert_eq!(e, Err(Unsupported::Managed(d.id).into()), "{}", d.name);
                continue;
            }
            let gates: Vec<_> = block
                .clocks()
                .iter()
                .filter(|g| matches!(g.kind, Kind::Branch(b) if b.parent == Some(d.id)))
                .map(|g| g.id)
                .collect();
            for f in r.rates {
                seen += 1;
                let hz = Demand::Rate(f.hz.into());
                let set = s.run(cc.set(&mut rails, &s, d.id, hz));
                assert_eq!(set, Ok(()), "{} at {}", d.name, f.hz);
                assert_eq!(cc.target(d.id), Ok(Some(f.hz)));
                let real = cc.rate(d.id).unwrap();
                // The crystal label of the Pongo output is not its rate.
                let want = if block == Block::CanoeDispccMx {
                    37_472_000
                } else {
                    f.hz
                };
                assert!(real.abs_diff(want) <= 500, "{} {want} {real}", d.name);
                for &id in &gates {
                    s.run(cc.set(&mut rails, &s, id, Demand::Gate)).unwrap();
                    assert_eq!(cc.rate(id), Ok(real));
                    s.run(cc.set(&mut rails, &s, id, Demand::Off)).unwrap();
                }
            }
            s.run(cc.set(&mut rails, &s, d.id, Demand::Off)).unwrap();
            if r.safe {
                // Parked on the crystal under hardware clock control.
                assert_eq!(word(&s, r.cmd + 4) & 0x10_371f, 0x10_0001, "{}", d.name);
            }
        }
        alive(&s);
        s.run(cc.stop(&mut rails, &s)).unwrap();
        dark(&rails);
    }
    // 619 rates in the tables less those of the seven managed roots.
    assert_eq!(seen, 619 - managed_rates());
}
fn managed_rates() -> usize {
    let mut n = 0;
    for block in Block::CANOE {
        for d in block.clocks() {
            if let Kind::Root(r) = d.kind
                && block.managed(d.id)
            {
                n += r.rates.len();
            }
        }
    }
    n
}
#[test]
fn gates_resets_and_probe() {
    for block in Block::CANOE {
        let (s, mut cc, mut rails) = running(block);
        for p in block.probe() {
            assert_eq!(word(&s, p.offset) & p.mask, p.value, "{p:x?}");
        }
        for d in block.clocks() {
            let Kind::Branch(g) = d.kind else { continue };
            if block.managed(d.id) {
                assert!(s.run(cc.set(&mut rails, &s, d.id, Demand::Gate)).is_err());
                continue;
            }
            let on = || word(&s, g.offset) & (1 << g.bit) != 0;
            assert!(!on(), "{}", d.name);
            s.run(cc.set(&mut rails, &s, d.id, Demand::Gate)).unwrap();
            assert!(on() && cc.enabled(d.id).unwrap(), "{}", d.name);
            s.run(cc.set(&mut rails, &s, d.id, Demand::Off)).unwrap();
            assert_eq!(on(), block.kept(d.id), "{}", d.name);
            assert_eq!(cc.enabled(d.id), Ok(false));
        }
        for (id, &reg) in block.resets().iter().enumerate() {
            let bit = 1 << block.reset_bit(id as u16);
            let rest = word(&s, reg) & !bit;
            cc.reset(id as u16, true).unwrap();
            assert_eq!(word(&s, reg), rest | bit);
            s.run(cc.pulse(&s, id as u16)).unwrap();
            assert_eq!(word(&s, reg), rest);
        }
        assert!(cc.reset(block.resets().len() as u16, true).is_err());
        alive(&s);
    }
}
#[test]
fn storage_consumers() {
    let (s, mut cc, mut rails) = running(Block::CanoeGcc);
    s.run(cc.set(
        &mut rails,
        &s,
        gcc::GCC_UFS_PHY_AXI_CLK,
        Demand::Rate(100_000_000),
    ))
    .unwrap();
    assert_eq!(cc.enabled(gcc::GCC_GPLL0), Ok(true));
    // The shared vote word, not the PLL's own controls.
    assert_eq!(word(&s, Block::CanoeGcc.pll_votes()) & 1, 1);
    assert!(cc.level(Rail::Cx) > 0);
    s.run(cc.set(&mut rails, &s, gcc::GCC_UFS_PHY_AXI_CLK, Demand::Off))
        .unwrap();
    assert_eq!(word(&s, Block::CanoeGcc.pll_votes()) & 1, 0);
    dark(&rails);
    // Reference switches have no source to report and take no rate.
    let (s, mut cc, mut rails) = running(Block::CanoeTcsrcc);
    let id = tcsrcc::TCSR_UFS_CLKREF_EN;
    s.run(cc.set(&mut rails, &s, id, Demand::Gate)).unwrap();
    assert_eq!(
        s.run(cc.set(&mut rails, &s, id, Demand::Rate(38_400_000))),
        Err(Unsupported::Gate(id).into())
    );
    assert_eq!(cc.enabled(id), Ok(true));
}
#[test]
fn phy_muxes() {
    let (s, mut cc, mut rails) = running(Block::CanoeGcc);
    let src = gcc::GCC_USB3_PRIM_PHY_PIPE_CLK_SRC;
    let gate = gcc::GCC_USB3_PRIM_PHY_PIPE_CLK;
    let Kind::Mux(mux) = Block::CanoeGcc.clock(src).unwrap().kind else {
        unreachable!()
    };
    // Idle, the crystal is selected at once: the USB domain wants it.
    s.run(cc.select(&mut rails, &s, src, 2)).unwrap();
    assert_eq!(word(&s, mux.offset) & 3, 2);
    s.run(cc.set(&mut rails, &s, gate, Demand::Gate)).unwrap();
    assert_eq!(cc.rate(gate), Ok(Inputs::XO));
    s.run(cc.select(&mut rails, &s, src, 0)).unwrap();
    assert_eq!(cc.rate(gate), Ok(INPUTS.usb_pipe));
    assert_eq!(word(&s, mux.offset) & 3, 0);
    for sel in [1, 3, 7] {
        assert_eq!(
            s.run(cc.select(&mut rails, &s, src, sel)),
            Err(Invalid::Config.into())
        );
    }
    assert_eq!(
        s.run(cc.select(&mut rails, &s, gate, 0)),
        Err(Invalid::Clock(gate).into())
    );
    s.run(cc.set(&mut rails, &s, gate, Demand::Off)).unwrap();
    s.with_device(|m, _| m.ignore = Some(mux.offset));
    let e = s.run(cc.select(&mut rails, &s, src, 2));
    assert!(matches!(e, Err(Error::Device(Fault::Readback(_)))), "{e:?}");
    assert_eq!(cc.state(), State::Failed);
    s.with_device(|m, _| m.ignore = None);
    s.run(cc.restore(&mut rails, &s)).unwrap();
}
/// Branches that Linux never looks at may read back anything.
#[test]
fn a_delayed_branch_is_not_read_back() {
    let (s, mut cc, mut rails) = running(Block::CanoeCamcc);
    let id = camcc::CAM_CC_CORE_AHB_CLK;
    s.with_device(|m, _| m.ignore = Some(0x2_1348));
    s.run(cc.set(&mut rails, &s, id, Demand::Gate)).unwrap();
    s.run(cc.set(&mut rails, &s, id, Demand::Off)).unwrap();
    assert_eq!(cc.state(), State::Running);
}
#[test]
fn panel_and_displayport() {
    use dispcc as d;
    let (s, mut cc, mut rails) = running(Block::CanoeDispcc);
    // The byte clock from the byte output, half of it on the interface
    // clock, and the pixel clock at two thirds of the pixel output.
    for (id, sel) in [
        (d::DISP_CC_MDSS_BYTE0_CLK_SRC, 2),
        (d::DISP_CC_MDSS_PCLK0_CLK_SRC, 1),
        (d::DISP_CC_MDSS_DPTX0_LINK_CLK_SRC, 1),
        (d::DISP_CC_MDSS_DPTX0_PIXEL0_CLK_SRC, 2),
    ] {
        s.run(cc.select(&mut rails, &s, id, sel)).unwrap();
    }
    let edits = [
        (d::DISP_CC_MDSS_BYTE0_CLK, 187_500_000),
        (d::DISP_CC_MDSS_BYTE0_INTF_CLK, 93_750_000),
        (d::DISP_CC_MDSS_PCLK0_CLK, 320_000_000),
        (d::DISP_CC_MDSS_DPTX0_LINK_CLK, 810_000_000),
        (d::DISP_CC_MDSS_DPTX0_PIXEL0_CLK, 148_500_000),
        (d::DISP_CC_MDSS_ESC0_CLK, 19_200_000),
    ]
    .map(|(id, hz)| Edit {
        id,
        demand: Demand::Rate(hz),
    });
    s.run(cc.apply(&mut rails, &s, &edits)).unwrap();
    for e in edits {
        let Demand::Rate(hz) = e.demand else {
            unreachable!()
        };
        let real = u64::from(cc.rate(e.id).unwrap());
        assert!(real.abs_diff(hz) <= 500, "{} {hz} {real}", e.id);
    }
    assert_eq!(cc.level(Rail::Mmcx), 256);
    assert_eq!(cc.level(Rail::Mx), 256);
    // A PHY rate in use is not swapped under its clocks.
    assert!(cc.set_inputs(Inputs::NONE).is_err());
    // Three quarters is beyond what the duty interval allows, and DP
    // takes it anyway.
    let px = d::DISP_CC_MDSS_DPTX0_PIXEL0_CLK;
    s.run(cc.set(&mut rails, &s, px, Demand::Rate(506_250_000)))
        .unwrap();
    assert_eq!(cc.rate(px), Ok(506_250_000));
    s.run(cc.set(&mut rails, &s, px, Demand::Rate(675_000_000)))
        .unwrap();
    assert_eq!(cc.rate(px), Ok(675_000_000));
    let mdp = d::DISP_CC_MDSS_MDP_CLK;
    assert_eq!(
        s.run(cc.set(&mut rails, &s, mdp, Demand::Rate(300_000_000))),
        Err(Unsupported::Managed(d::DISP_CC_MDSS_MDP_CLK_SRC).into())
    );
    s.run(cc.set(&mut rails, &s, mdp, Demand::Gate)).unwrap();
    s.run(cc.stop(&mut rails, &s)).unwrap();
    dark(&rails);
}
#[test]
fn oscillator_calibrates_once() {
    let block = Block::CanoeDispccMx;
    let Kind::Pll(p) = block.clock(dispcc_mx::DISP_CC_PLL2).unwrap().kind else {
        unreachable!()
    };
    assert!(matches!(p.layout, Layout::Pongo(_)));
    let (s, mut cc, mut rails) = running(block);
    // Standby, and running from its own clock from now on.
    assert_eq!(word(&s, p.base + 4), 0);
    let writes = s.with_device(|m, _| m.writes.len());
    s.run(cc.set(&mut rails, &s, dispcc_mx::DISP_CC_OSC_CLK, Demand::Gate))
        .unwrap();
    s.run(cc.set(
        &mut rails,
        &s,
        dispcc_mx::DISP_CC_OSC_CLK_SRC,
        Demand::Rate(38_400_000),
    ))
    .unwrap();
    // 1171 cycles of the 32 kHz sleep clock.
    assert_eq!(cc.rate(dispcc_mx::DISP_CC_PLL2), Ok(1171 * 32_000));
    let l = p.base + 0x10;
    s.with_device(|m, _| assert!(m.writes[writes..].iter().all(|w| w.0 != l)));
    // A calibration cut short is repeated, a finished one is not.
    for k in 0..200 {
        let s = Sim::new(Model::new(block), DMA_BASE);
        s.with_device(|m, _| m.stall = Some(Stall::Lock));
        let mut cc = attach(&s, block);
        let mut rails = Supplies::default();
        if s.run(cut(k, cc.start(&mut rails, &s))).is_some() {
            break;
        }
        s.with_device(|m, _| m.stall = None);
        s.run(cc.restore(&mut rails, &s)).unwrap();
        s.run(cc.set(&mut rails, &s, dispcc_mx::DISP_CC_OSC_CLK, Demand::Gate))
            .unwrap();
        alive(&s);
    }
}
/// A Taycan PLL calibrates at its own multiplier when it starts, and the
/// supply must allow that.
#[test]
fn calibration_raises_the_supply() {
    let block = Block::CanoeVideocc;
    let (s, mut cc, mut rails) = running(block);
    let id = videocc::VIDEO_CC_PLL0;
    // The process calibration factor is 0x44: 1.3056 GHz.
    s.run(cc.set(&mut rails, &s, id, Demand::Rate(360_000_000)))
        .unwrap();
    assert_eq!(
        rails.attempts,
        [(Rail::Mxc, 56), (Rail::Mxc, 52)],
        "{:?}",
        rails.attempts
    );
    // Calibrated, it starts at its own level.
    s.run(cc.set(&mut rails, &s, id, Demand::Off)).unwrap();
    rails.attempts.clear();
    s.run(cc.set(&mut rails, &s, id, Demand::Rate(360_000_000)))
        .unwrap();
    assert_eq!(rails.attempts, [(Rail::Mxc, 52)]);
}
#[test]
fn memory_handshake() {
    for (block, id) in [
        (Block::CanoeVideocc, videocc::VIDEO_CC_MVS0_FREERUN_CLK),
        (Block::CanoeEvacc, evacc::EVA_CC_MVS0_FREERUN_CLK),
    ] {
        let mem = block.memory(id).unwrap();
        let (s, mut cc, mut rails) = running(block);
        s.run(cc.set(&mut rails, &s, id, Demand::Gate)).unwrap();
        assert_eq!(word(&s, mem.offset) & mem.mask, 0);
        s.run(cc.set(&mut rails, &s, id, Demand::Off)).unwrap();
        assert_eq!(word(&s, mem.offset) & mem.mask, mem.mask);
        s.with_device(|m, _| m.stall = Some(Stall::Memory));
        let e = s.run(cc.set(&mut rails, &s, id, Demand::Gate));
        assert!(
            matches!(
                e,
                Err(Error::Timeout {
                    waiting_for: Wait::Memory,
                    ..
                })
            ),
            "{e:?}"
        );
        s.with_device(|m, _| m.stall = None);
        s.run(cc.restore(&mut rails, &s)).unwrap();
        s.run(cc.set(&mut rails, &s, id, Demand::Gate)).unwrap();
        alive(&s);
    }
}
#[test]
fn a_gate_behind_an_idle_network_counts_as_open() {
    let (s, mut cc, mut rails) = running(Block::CanoeGcc);
    s.with_device(|m, _| m.noc = true);
    let id = gcc::GCC_CFG_NOC_USB3_PRIM_AXI_CLK;
    s.run(cc.set(&mut rails, &s, id, Demand::Gate)).unwrap();
    assert_eq!(cc.enabled(id), Ok(true));
    s.run(cc.set(&mut rails, &s, id, Demand::Off)).unwrap();
}
#[test]
fn firmware_clocks_are_adopted() {
    let block = Block::CanoeGcc;
    let id = gcc::GCC_UFS_PHY_AHB_CLK;
    let Kind::Branch(g) = block.clock(id).unwrap().kind else {
        unreachable!()
    };
    let mut model = Model::new(block);
    model.poke(g.offset, 1 << g.bit);
    let s = Sim::new(model, DMA_BASE);
    let mut cc = attach(&s, block);
    let mut rails = Supplies::default();
    s.run(cc.start(&mut rails, &s)).unwrap();
    assert_eq!(cc.enabled(id), Ok(true));
    s.run(cc.sync(&mut rails, &s)).unwrap();
    assert_eq!(cc.enabled(id), Ok(false));
}
/// The clocks behind one PLL refuse rates that need two.
#[test]
fn shared_pll_conflict() {
    let (s, mut cc, mut rails) = running(Block::CanoeVideocc);
    let id = videocc::VIDEO_CC_PLL1;
    let root = videocc::VIDEO_CC_MVS0_CLK_SRC;
    let Kind::Root(r) = Block::CanoeVideocc.clock(root).unwrap().kind else {
        unreachable!()
    };
    let top = r.rates.last().unwrap();
    s.run(cc.set(&mut rails, &s, root, Demand::Rate(top.hz.into())))
        .unwrap();
    let before = s.with_device(|m, _| m.writes.len());
    assert_eq!(
        s.run(cc.set(&mut rails, &s, id, Demand::Rate(2_400_000_000))),
        Err(Invalid::Conflict.into())
    );
    assert_eq!(cc.state(), State::Running);
    assert_eq!(before, s.with_device(|m, _| m.writes.len()));
}
struct Case {
    block: Block,
    id: u16,
    hz: [u64; 2],
}
const CASES: [Case; 5] = [
    Case {
        block: Block::CanoeGcc,
        id: gcc::GCC_UFS_PHY_AXI_CLK,
        hz: [100_000_000, 201_500_000],
    },
    Case {
        block: Block::CanoeGpucc,
        id: gpucc::GPU_CC_CX_GMU_CLK,
        hz: [475_000_000, 700_000_000],
    },
    Case {
        block: Block::CanoeVideocc,
        id: videocc::VIDEO_CC_MVS0_CLK,
        hz: [240_000_000, 338_000_000],
    },
    Case {
        block: Block::CanoeCambistmclkcc,
        id: cambistmclkcc::CAM_BIST_MCLK_CC_MCLK0_CLK,
        hz: [24_000_000, 68_571_429],
    },
    Case {
        block: Block::CanoeCamcc,
        id: camcc::CAM_CC_ICP_0_CLK,
        hz: [500_000_000, 600_000_000],
    },
];
#[test]
fn stuck_signals_are_named_and_recoverable() {
    for c in &CASES {
        for (stall, label) in [
            (Stall::Branch, Wait::BranchOn),
            (Stall::Root, Wait::Root),
            (Stall::Update, Wait::Update),
            (Stall::Lock, Wait::PllLock),
            (Stall::Latch, Wait::Latch),
        ] {
            let (s, mut cc, mut rails) = running(c.block);
            // Only a retune of a PLL that left reset needs the latch.
            let live = stall == Stall::Latch;
            if live {
                s.run(cc.set(&mut rails, &s, c.id, Demand::Rate(c.hz[0])))
                    .unwrap();
            }
            s.with_device(|m, _| m.stall = Some(stall));
            let r = s.run(cc.set(&mut rails, &s, c.id, Demand::Rate(c.hz[1])));
            if live && r.is_ok() {
                // A fixed PLL, or one already at the rate.
                continue;
            }
            let Err(Error::Timeout { waiting_for, .. }) = r else {
                panic!("{:?} {stall:?} {r:?}", c.block)
            };
            assert_eq!(waiting_for, label, "{stall:?}");
            assert_eq!(cc.state(), State::Failed);
            s.with_device(|m, _| m.stall = None);
            s.run(cc.restore(&mut rails, &s)).unwrap();
            s.run(cc.set(&mut rails, &s, c.id, Demand::Rate(c.hz[1])))
                .unwrap();
            assert!(u64::from(cc.rate(c.id).unwrap()).abs_diff(c.hz[1]) <= 500);
            s.run(cc.stop(&mut rails, &s)).unwrap();
            dark(&rails);
        }
    }
}
#[test]
fn cancellation_at_every_wait() {
    let mut cuts = 0;
    for c in &CASES {
        for k in 0.. {
            let (s, mut cc, mut rails) = running(c.block);
            rails.delay = us(3);
            s.run(cc.set(&mut rails, &s, c.id, Demand::Rate(c.hz[0])))
                .unwrap();
            let up = cc.set(&mut rails, &s, c.id, Demand::Rate(c.hz[1]));
            if s.run(cut(k, up)).is_some() {
                break;
            }
            cuts += 1;
            assert_eq!(cc.state(), State::Changing);
            // Drop the recovery once too.
            let _ = s.run(cut(k, cc.restore(&mut rails, &s)));
            s.run(cc.restore(&mut rails, &s)).unwrap();
            assert!(u64::from(cc.rate(c.id).unwrap()).abs_diff(c.hz[0]) <= 500);
            s.run(cc.set(&mut rails, &s, c.id, Demand::Rate(c.hz[1])))
                .unwrap();
            assert!(u64::from(cc.rate(c.id).unwrap()).abs_diff(c.hz[1]) <= 500);
            alive(&s);
            s.run(cc.stop(&mut rails, &s)).unwrap();
            dark(&rails);
        }
    }
    println!("{cuts} cuts");
    assert!(cuts >= 15);
}
/// Against a search of every fraction the counter can hold.
#[test]
fn nearest_ratio() {
    use qcom_cc::wire::ratio;
    let max = 15;
    for num in 1..60u32 {
        for den in 1..60 {
            let error = |n: u32, d: u32| {
                // |num/den - n/d| scaled by a common denominator.
                (u64::from((num * d).abs_diff(n * den)), u64::from(d))
            };
            let less = |a: (u64, u64), b: (u64, u64)| a.0 * b.1 < b.0 * a.1;
            let mut best = (1, 1);
            for n in 1..=max {
                for d in 1..=max {
                    if less(error(n, d), error(best.0, best.1)) {
                        best = (n, d);
                    }
                }
            }
            let Some((n, d)) = ratio(num, den, max as u16) else {
                // Nearer to nothing than to the smallest fraction.
                assert!(num * max < den, "{num}/{den}");
                continue;
            };
            let got = error(n.into(), d.into());
            assert!(n <= 15 && d <= 15);
            // Linux takes the convergent on a tie at the boundary.
            assert!(
                !less(error(best.0, best.1), got),
                "{num}/{den} {n}/{d} {best:?}"
            );
        }
    }
    assert_eq!(ratio(675_000_000, 148_500_000, u16::MAX), Some((50, 11)));
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut cc = Controller::new(
        hw::testing::ZeroMmio,
        Config::new(Block::CanoeCamcc, INPUTS),
    );
    let mut rails = Supplies::default();
    let f = cc.select(&mut rails, &h, 0, 0);
    hw::testing::assert_send(&f);
    println!("select {}", size_of_val(&f));
    drop(f);
    println!("controller {}", size_of_val(&cc));
}
