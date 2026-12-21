//! Display roots, firmware DFS data and failed transitions.
use clock::{Demand, Manager, Provider};
use hw::time::us;
use qcom_cc::{
    Block, Config, Controller, Edit, Error, Inputs, Invalid, Rail, Rails, State, Wait,
    dispcc::{
        DISP_CC_MDSS_BYTE0_CLK as BYTE, DISP_CC_MDSS_MDP_CLK as MDP,
        DISP_CC_MDSS_PCLK0_CLK as PIXEL,
    },
    gcc::{
        GCC_CAMSS_MCLK0_CLK as MCLK, GCC_CAMSS_MCLK0_CLK_SRC as MCLK_ROOT,
        GCC_CAMSS_OPE_CLK as OPE, GCC_DISP_GPLL0_DIV_CLK_SRC as DISP_SRC, GCC_PDM_AHB_CLK as PDM,
        GCC_QUPV3_WRAP0_S0_CLK as SE, GCC_QUPV3_WRAP0_S0_CLK_SRC as SE_ROOT,
        GCC_QUPV3_WRAP1_S4_CLK as HOLD, GCC_UFS_PHY_AXI_CLK as UFS,
        GCC_USB30_PRIM_MASTER_CLK as USB, GPLL0, GPLL8,
    },
    regs::{CFG_RCGR, D_REG, SE_CMD_DFSR},
    tree::{Kind, Root},
};
use qcom_cc_model::{Model, Stall, Supplies};
use sim::{DMA_BASE, Sim, SimMmio};
fn running(block: Block) -> (Sim<Model>, Controller<SimMmio<Model>>, Supplies) {
    let s = Sim::new(Model::new(block), DMA_BASE);
    let mut cc = Controller::new(s.mmio(), Config::new(block, Inputs::default()));
    let mut rails = Supplies::default();
    s.run(cc.start(&mut rails, &s)).unwrap();
    s.run(cc.sync(&mut rails, &s)).unwrap();
    (s, cc, rails)
}
fn root(id: u16) -> Root {
    let Kind::Root(r) = Block::Gcc.clock(id).unwrap().kind else {
        unreachable!()
    };
    r
}
#[test]
fn display_inputs() {
    let (s, mut cc, mut rails) = running(Block::Dispcc);
    assert_eq!(
        s.run(cc.set(&mut rails, &s, PIXEL, Demand::Rate(90_000_000))),
        Err(Error::Invalid(Invalid::Input))
    );
    let inputs = Inputs {
        dsi: 240_000_000,
        byte: 300_000_000,
        gcc_disp: 300_000_000,
        ..Inputs::default()
    };
    cc.set_inputs(inputs).unwrap();
    for (id, rate) in [(PIXEL, 90_000_000), (BYTE, 150_000_000), (MDP, 448_000_000)] {
        s.run(cc.set(&mut rails, &s, id, Demand::Rate(rate)))
            .unwrap();
        assert!(u64::from(cc.rate(id).unwrap()).abs_diff(rate) < 500);
    }
    assert_eq!(cc.level(Rail::Cx), 256);
    assert!(cc.set_inputs(Inputs::default()).is_err());
    assert!(
        s.run(cc.set(&mut rails, &s, PIXEL, Demand::Rate(81_000_000)))
            .is_err()
    );
    assert_eq!(cc.rate(PIXEL), Ok(90_000_000));
    s.run(cc.stop(&mut rails, &s)).unwrap();
    assert_eq!(rails.levels, [0, 0]);
}
#[test]
fn handoff_and_pins() {
    let mut model = Model::new(Block::Gcc);
    let Kind::Branch(gate) = Block::Gcc.clock(PDM).unwrap().kind else {
        unreachable!()
    };
    model.poke(gate.offset, 1 << gate.bit);
    let s = Sim::new(model, DMA_BASE);
    let mut cc = Controller::new(s.mmio(), Config::new(Block::Gcc, Inputs::default()));
    cc.protect(HOLD).unwrap();
    let mut rails = Supplies::default();
    s.run(cc.start(&mut rails, &s)).unwrap();
    assert_eq!(cc.enabled(PDM), Ok(true));
    assert_eq!(cc.requested(PDM), Ok(Demand::Off));
    s.run(cc.sync(&mut rails, &s)).unwrap();
    assert_eq!(cc.enabled(PDM), Ok(false));
    assert_eq!(cc.enabled(HOLD), Ok(true));
    assert_eq!(cc.rate(DISP_SRC), Ok(300_000_000));
    s.run(cc.set(&mut rails, &s, DISP_SRC, Demand::Rate(180_000_000)))
        .unwrap();
    assert_eq!(cc.rate(DISP_SRC), Ok(200_000_000));
    s.run(cc.stop(&mut rails, &s)).unwrap();
    assert_eq!(cc.enabled(HOLD), Ok(true));
}
#[test]
fn shared_parents_and_conflict() {
    let (s, mut cc, mut rails) = running(Block::Gcc);
    let mut clients = Manager::<u16, 3>::new();
    for (i, id, rate) in [
        (0, UFS, 50_000_000),
        (1, UFS, 180_000_000),
        (2, USB, 200_000_000),
    ] {
        s.run(
            clients
                .port(&mut cc, i)
                .request(&mut rails, &s, id, Demand::Rate(rate)),
        )
        .unwrap();
    }
    assert_eq!(cc.target(UFS), Ok(Some(200_000_000)));
    s.run(
        clients
            .port(&mut cc, 1)
            .request(&mut rails, &s, UFS, Demand::Off),
    )
    .unwrap();
    assert_eq!(cc.target(UFS), Ok(Some(50_000_000)));
    assert_eq!(cc.enabled(GPLL0), Ok(true));
    let before = s.with_device(|m, _| m.writes.len());
    let edits = [
        Edit {
            id: OPE,
            demand: Demand::Rate(200_000_000),
        },
        Edit {
            id: GPLL8,
            demand: Demand::Rate(1_200_000_000),
        },
    ];
    assert_eq!(
        s.run(cc.apply(&mut rails, &s, &edits)),
        Err(Error::Invalid(Invalid::Conflict))
    );
    assert_eq!(before, s.with_device(|m, _| m.writes.len()));
    assert_eq!(cc.state(), State::Running);
}
#[test]
fn dfs() {
    let (s, mut cc, mut rails) = running(Block::Gcc);
    let r = root(SE_ROOT);
    let levels = core::array::from_fn(|i| r.rates[i]);
    s.with_device(|m, _| m.dfs(SE_ROOT, levels, 0));
    assert_eq!(cc.dfs_level(SE_ROOT, 5).unwrap().hz, 48_000_000);
    let before = s.with_device(|m, _| m.writes.len());
    s.run(cc.set(&mut rails, &s, SE, Demand::Rate(47_000_000)))
        .unwrap();
    assert_eq!(cc.dfs_index(SE_ROOT), Ok(Some(5)));
    assert_eq!(cc.target(SE), Ok(Some(48_000_000)));
    assert_eq!(cc.rate(SE), Ok(7_372_800));
    s.with_device(|m, _| {
        assert!(
            !m.writes[before..]
                .iter()
                .any(|(o, _)| (r.cmd..r.cmd + 0xc0).contains(o))
        );
        m.poke(r.cmd + SE_CMD_DFSR.offset, 1 | 5 << 1);
    });
    assert_eq!(cc.rate(SE), Ok(48_000_000));
    s.with_device(|m, _| m.poke(r.cmd + SE_CMD_DFSR.offset, 31));
    assert!(cc.rate(SE).is_err());
}
#[test]
fn dynamic_retune_and_duty() {
    let (s, mut cc, mut rails) = running(Block::Gcc);
    for hz in [200_000_000, 580_000_000, 266_600_000] {
        s.run(cc.set(&mut rails, &s, OPE, Demand::Rate(hz)))
            .unwrap();
        assert!(u64::from(cc.rate(OPE).unwrap()).abs_diff(hz) <= 500);
    }
    s.run(cc.set(&mut rails, &s, MCLK, Demand::Rate(24_000_000)))
        .unwrap();
    let mclk = root(MCLK_ROOT);
    let d = mclk.cmd + D_REG.offset;
    let before = s.with_device(|m, _| m.word(d));
    s.run(cc.duty(&mut rails, &s, MCLK_ROOT, 1, 4)).unwrap();
    let after = s.with_device(|m, _| m.word(d));
    assert_ne!(before, after);
    assert_eq!(!after & 255, 10);
    assert_eq!(cc.rate(MCLK), Ok(24_000_000));
    s.run(cc.set(&mut rails, &s, MCLK, Demand::Off)).unwrap();
    s.with_device(|m, _| assert_eq!(m.word(mclk.cmd + CFG_RCGR.offset) & 0x371f, 1));
}
#[test]
fn recovery() {
    for (stall, id, hz, label) in [
        (Stall::Branch, UFS, 100_000_000, Wait::BranchOn),
        (Stall::Root, UFS, 100_000_000, Wait::Root),
        (Stall::Update, UFS, 100_000_000, Wait::Update),
        (Stall::Lock, UFS, 100_000_000, Wait::PllActive),
        (Stall::Latch, OPE, 580_000_000, Wait::Latch),
        (Stall::Release, OPE, 580_000_000, Wait::Release),
    ] {
        let (s, mut cc, mut rails) = running(Block::Gcc);
        s.with_device(|m, _| m.stall = Some(stall));
        let failed = s.run(cc.set(&mut rails, &s, id, Demand::Rate(hz)));
        assert!(
            matches!(failed,Err(Error::Timeout{waiting_for,..})if waiting_for==label),
            "{stall:?} {failed:?}"
        );
        assert_eq!(cc.state(), State::Failed);
        assert_eq!(cc.requested(id), Ok(Demand::Off));
        s.with_device(|m, _| m.stall = None);
        s.run(cc.restore(&mut rails, &s)).unwrap();
        assert_eq!(cc.state(), State::Running);
        assert_eq!(rails.levels, [0, 0]);
        s.run(cc.set(&mut rails, &s, id, Demand::Rate(hz))).unwrap();
    }
}
#[test]
fn voltage_order() {
    let (s, mut cc, mut rails) = running(Block::Gcc);
    let before = s.with_device(|m, _| m.writes.len());
    rails.fail = Some((rails.attempts.len(), hw::Kind::Device));
    assert!(
        s.run(cc.set(&mut rails, &s, UFS, Demand::Rate(240_000_000)))
            .is_err()
    );
    assert_eq!(s.with_device(|m, _| m.writes.len()), before);
    s.run(cc.restore(&mut rails, &s)).unwrap();
    rails.delay = us(20);
    s.run(cc.set(&mut rails, &s, UFS, Demand::Rate(240_000_000)))
        .unwrap();
    assert_eq!(rails.levels[0], 384);
    rails.fail = Some((rails.attempts.len(), hw::Kind::Device));
    assert!(s.run(cc.set(&mut rails, &s, UFS, Demand::Off)).is_err());
    let Kind::Branch(g) = Block::Gcc.clock(UFS).unwrap().kind else {
        unreachable!()
    };
    s.with_device(|m, _| assert_eq!(m.word(g.offset) & (1 << g.bit), 0));
    s.run(cc.restore(&mut rails, &s)).unwrap();
    assert_eq!(cc.rate(UFS), Ok(240_000_000));
}
#[test]
fn shared_railway() {
    use qcom_rpm_regulator::{Config as Policy, Controller as Supply, Key, Scope, Type};
    use rpm::{Resource, Set};
    let s = Sim::new(Model::new(Block::Gcc), DMA_BASE);
    let mut cc = Controller::new(s.mmio(), Config::new(Block::Gcc, Inputs::default()));
    let rail = |r| {
        Supply::<2>::new(Policy {
            resource: Resource::new(r, 0),
            ty: Type::Smps,
            enable_time: us(0),
            slew_uv_per_us: 0,
        })
    };
    let mut cx = rail(*b"rwcx");
    let mut mx = rail(*b"rwmx");
    let mut bus = rpm_model::Model::default();
    s.run(cx.start(&mut bus, &s)).unwrap();
    s.run(mx.start(&mut bus, &s)).unwrap();
    let mut pair = Rails {
        bus: &mut bus,
        cx: &mut cx.port(0, Scope::Active, false),
        mx: &mut mx.port(0, Scope::Active, false),
    };
    s.run(cc.start(&mut pair, &s)).unwrap();
    s.run(cc.set(&mut pair, &s, MCLK, Demand::Rate(24_000_000)))
        .unwrap();
    assert_eq!(cx.aggregate(Set::Active).get(Key::Level), Some(64));
    // GPLL9 drives MCLK from its /4 output. Its 1.92 GHz VCO fits SVS.
    assert_eq!(mx.aggregate(Set::Active).get(Key::Level), Some(128));
    let mut pair = Rails {
        bus: &mut bus,
        cx: &mut cx.port(0, Scope::Active, false),
        mx: &mut mx.port(0, Scope::Active, false),
    };
    s.run(cc.set(&mut pair, &s, MCLK, Demand::Off)).unwrap();
    s.run(cc.set(
        &mut pair,
        &s,
        qcom_cc::gcc::GPLL9,
        Demand::Rate(2_400_000_000),
    ))
    .unwrap();
    assert_eq!(cc.level(Rail::Mx), 128);
    s.run(cc.set(
        &mut pair,
        &s,
        qcom_cc::gcc::GPLL9,
        Demand::Rate(2_400_001_000),
    ))
    .unwrap();
    assert_eq!(mx.aggregate(Set::Active).get(Key::Level), Some(256));
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut cc = Controller::new(
        hw::testing::ZeroMmio,
        Config::new(Block::Gcc, Inputs::default()),
    );
    let mut rails = Supplies::default();
    {
        let f = cc.start(&mut rails, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = cc.set(&mut rails, &h, UFS, Demand::Gate);
        hw::testing::assert_send(&f);
        println!("set {}", size_of_val(&f));
    }
    {
        let f = cc.sync(&mut rails, &h);
        hw::testing::assert_send(&f);
        println!("sync {}", size_of_val(&f));
    }
    {
        let f = cc.stop(&mut rails, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = cc.pulse(&h, 0);
        hw::testing::assert_send(&f);
        println!("pulse {}", size_of_val(&f));
    }
    {
        let f = cc.restore(&mut rails, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
}

#[test]
fn cancelled_vote() {
    let (s, mut cc, mut rails) = running(Block::Gcc);
    rails.delay = us(30);
    assert!(
        s.run_within(
            us(5),
            cc.set(&mut rails, &s, UFS, Demand::Rate(200_000_000))
        )
        .is_none()
    );
    assert_eq!(cc.state(), State::Changing);
    assert_eq!(cc.requested(UFS), Ok(Demand::Off));
    s.run(cc.restore(&mut rails, &s)).unwrap();
    assert_eq!(rails.levels, [0, 0]);
    s.run(cc.set(&mut rails, &s, UFS, Demand::Rate(1))).unwrap();
    assert_eq!(cc.requested(UFS), Ok(Demand::Rate(1)));
    assert_eq!(cc.target(UFS), Ok(Some(25_000_000)));
}

#[test]
fn pll_and_display_roots() {
    use hw::Window;
    use qcom_cc::dispcc::{DISP_CC_MDSS_BYTE0_INTF_CLK as INTF, DISP_CC_MDSS_ESC0_CLK as ESC};
    use qcom_dsi::{Phy, PhyConfig, PhyTimeouts, phy::Lane, pll::Clocks};
    use qcom_dsi_model::{PLL_OFFSET, PhyModel};
    let (g, mut gcc, mut gv) = running(Block::Gcc);
    g.run(gcc.set(&mut gv, &g, DISP_SRC, Demand::Rate(300_000_000)))
        .unwrap();
    let block = Block::Dispcc;
    let Kind::Divider(div) = block
        .clock(qcom_cc::dispcc::DISP_CC_MDSS_BYTE0_DIV_CLK_SRC)
        .unwrap()
        .kind
    else {
        unreachable!()
    };
    assert!(div.read_only);
    let mut model = Model::new(block);
    model.poke(div.offset, 1);
    let s = Sim::new(model, DMA_BASE);
    let mut cc = Controller::new(s.mmio(), Config::new(block, Inputs::default()));
    let mut rails = Supplies::default();
    s.run(cc.start(&mut rails, &s)).unwrap();
    s.run(cc.sync(&mut rails, &s)).unwrap();
    let link = dsi_model::LINK;
    let m = Sim::new(PhyModel::default(), DMA_BASE);
    let pll = Window::new(m.mmio(), PLL_OFFSET);
    let mut phy = Phy::new(
        m.mmio(),
        PhyConfig {
            pads: dsi::link::Lanes::STRAIGHT,
            count: link.lanes,
            lanes: [Lane::default(); 5],
            timing: [0; 12],
            external: false,
            timeouts: PhyTimeouts::LINUX,
        },
    )
    .unwrap();
    m.run(phy.enable(&m)).unwrap();
    for bit in [1_107_000_000, 576_000_000, 1_728_000_000] {
        let clocks = Clocks::video(&link, Some(bit)).unwrap();
        let plan = m.run(phy.lock(&m, &pll, clocks)).unwrap();
        let rates = plan.nominal().unwrap();
        assert_eq!(rates.pixel, bit / 6);
        assert_eq!(rates.byte, bit / 8);
        assert_eq!(rates.byte_intf(), bit / 16);
        let live = phy.clock_rates(&pll).unwrap();
        assert!(rates.bit.abs_diff(live.bit) <= 147);
        assert!(rates.pixel.abs_diff(live.pixel) <= 25);
        assert!(rates.byte.abs_diff(live.byte) <= 19);
        cc.set_inputs(Inputs {
            byte: rates.byte,
            dsi: rates.pixel,
            gcc_disp: gcc.rate(DISP_SRC).unwrap(),
            ..Inputs::default()
        })
        .unwrap();
        let consumers = [
            (PIXEL, rates.pixel),
            (BYTE, rates.byte),
            (INTF, rates.byte_intf()),
            (ESC, 19_200_000),
            (MDP, 300_000_000),
        ];
        let edits = consumers.map(|(id, hz)| Edit {
            id,
            demand: Demand::Rate(u64::from(hz)),
        });
        s.run(cc.apply(&mut rails, &s, &edits)).unwrap();
        for (id, hz) in consumers {
            assert_eq!(cc.enabled(id), Ok(true));
            assert_eq!(cc.rate(id), Ok(hz));
        }
        assert!(cc.set_inputs(Inputs::default()).is_err());
        let off = edits.map(|e| Edit {
            id: e.id,
            demand: Demand::Off,
        });
        s.run(cc.apply(&mut rails, &s, &off)).unwrap();
        cc.set_inputs(Inputs::default()).unwrap();
        m.run(phy.unlock(&m, &pll)).unwrap();
        assert!(phy.clock_rates(&pll).is_err());
    }
    phy.disable(&m).unwrap();
    s.run(cc.stop(&mut rails, &s)).unwrap();
    g.run(gcc.stop(&mut gv, &g)).unwrap();
    assert_eq!(rails.levels, [0, 0]);
    assert_eq!(gv.levels, [0, 0]);
}

#[test]
fn all_block_resets_keep_the_first_edge_until_release() {
    for block in [Block::Gcc, Block::Dispcc] {
        let s = Sim::new(Model::new(block), DMA_BASE);
        let mut cfg = Config::new(block, Inputs::default());
        cfg.timeouts.reset = us(23);
        let mut cc = Controller::new(s.mmio(), cfg);
        let mut rails = Supplies::default();
        s.run(cc.start(&mut rails, &s)).unwrap();
        for (i, &reg) in block.resets().iter().enumerate() {
            let id = i as u16;
            let other = ((i + 1) % block.resets().len()) as u16;
            let start_record = s.records().len();
            let begin = s.now();
            s.with_device(|m, _| {
                m.poke(reg, 0x50);
                m.writes.clear();
            });
            assert_eq!(s.run_within(us(3), cc.pulse(&s, id)), None);
            assert_eq!(s.with_device(|m, _| m.word(reg)), 0x51);
            assert_eq!(cc.reset(id, false), Err(Invalid::State.into()));
            assert_eq!(s.run(cc.pulse(&s, other)), Err(Invalid::State.into()));
            assert_eq!(s.run(cc.stop(&mut rails, &s)), Err(Invalid::State.into()));
            assert_eq!(s.run_within(us(19), cc.pulse(&s, id)), None);
            if i % 2 == 0 {
                s.run(cc.restore(&mut rails, &s)).unwrap();
            } else {
                s.run(cc.pulse(&s, id)).unwrap();
            }
            let edges: Vec<_> = s.records()[start_record..]
                .iter()
                .filter_map(|e| match e.record {
                    probe::Record::Mmio(io) if io.offset == reg && io.is_write() => {
                        Some((e.at.since(begin), io.value))
                    }
                    _ => None,
                })
                .collect();
            assert_eq!(edges, [(us(0), 0x51), (us(23), 0x50)]);
            assert_eq!(cc.pending_reset(), None);
            assert_eq!(cc.state(), State::Running);
        }
    }
}

#[test]
fn reset_readback_failure_does_not_lose_the_held_line() {
    let (s, mut cc, mut rails) = running(Block::Gcc);
    let reg = Block::Gcc.resets()[0];
    s.with_device(|m, _| m.ignore = Some(reg));
    let before = s.now();
    assert!(s.run(cc.pulse(&s, 0)).is_err());
    assert_eq!(cc.state(), State::Failed);
    assert_eq!(cc.pending_reset(), Some(0));
    assert_eq!(cc.reset(0, false), Err(Invalid::State.into()));
    s.with_device(|m, _| m.ignore = None);
    s.run(cc.restore(&mut rails, &s)).unwrap();
    assert!(s.now().since(before) >= us(1));
    assert_eq!(cc.pending_reset(), None);
    assert_eq!(s.run_within(us(0), cc.pulse(&s, 0)), None);
    s.with_device(|m, _| m.ignore = Some(reg));
    assert!(s.run(cc.pulse(&s, 0)).is_err());
    assert_eq!(cc.pending_reset(), Some(0));
    assert_eq!(s.with_device(|m, _| m.word(reg)) & 1, 1);
    s.with_device(|m, _| m.ignore = None);
    s.run(cc.pulse(&s, 0)).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(reg)) & 1, 0);
    assert_eq!(cc.pending_reset(), None);
}

#[test]
fn interrupted_pll_load_and_settle_precede_clock_restore() {
    for (cut, deadline) in [(2, 15), (17, 55)] {
        let s = Sim::new(Model::new(Block::Gcc), DMA_BASE);
        let mut cfg = Config::new(Block::Gcc, Inputs::default());
        cfg.timeouts.latch = us(15);
        cfg.timeouts.settle = us(40);
        let mut cc = Controller::new(s.mmio(), cfg);
        let mut rails = Supplies::default();
        s.run(cc.start(&mut rails, &s)).unwrap();
        s.run(cc.sync(&mut rails, &s)).unwrap();
        assert_eq!(
            s.run_within(
                us(cut),
                cc.set(&mut rails, &s, OPE, Demand::Rate(580_000_000))
            ),
            None
        );
        let n = s.records().len();
        assert_eq!(
            s.run_within(us(deadline - cut - 1), cc.restore(&mut rails, &s)),
            None
        );
        assert!(
            !s.records()[n..]
                .iter()
                .any(|e| matches!(e.record, probe::Record::Mmio(_)))
        );
        s.run(cc.restore(&mut rails, &s)).unwrap();
        assert_eq!(cc.requested(OPE), Ok(Demand::Off));
        assert_eq!(rails.levels, [0, 0]);
    }
}

#[test]
fn unlatched_mnd_or_pll_fraction_cannot_publish_a_new_rate() {
    use qcom_cc::{
        Fault,
        regs::{M_REG, N_REG, PLL_FRAC},
    };
    let Kind::Pll(pll) = Block::Gcc.clock(GPLL8).unwrap().kind else {
        unreachable!()
    };
    let mclk = root(MCLK_ROOT);
    for (id, hz, field) in [
        (MCLK, 24_000_000, mclk.cmd + M_REG.offset),
        (MCLK, 24_000_000, mclk.cmd + N_REG.offset),
        (MCLK, 24_000_000, mclk.cmd + D_REG.offset),
        (OPE, 580_000_000, pll.base + PLL_FRAC.offset),
    ] {
        let (s, mut cc, mut rails) = running(Block::Gcc);
        s.with_device(|m, _| m.ignore = Some(field));
        let result = s.run(cc.set(&mut rails, &s, id, Demand::Rate(hz)));
        assert!(
            matches!(result, Err(Error::Device(Fault::Readback(_)))),
            "{field:#x}: {result:?}"
        );
        assert_eq!(cc.state(), State::Failed);
        assert_eq!(cc.requested(id), Ok(Demand::Off));
        s.with_device(|m, _| m.ignore = None);
        s.run(cc.restore(&mut rails, &s)).unwrap();
        s.run(cc.set(&mut rails, &s, id, Demand::Rate(hz))).unwrap();
        assert!(u64::from(cc.rate(id).unwrap()).abs_diff(hz) <= 500);
    }
}
