//! Divider and PLL tests.
use dsi::link::Lanes;
use hw::Window;
use proptest::prelude::*;
use qcom_dsi::{
    Error, Fault, Invalid, Phy, PhyState, Wait,
    regs::{LANE_CFG0, LN_LPRX, PLL_CNTRL, PLL_FRAC_DIV_START_HIGH_1, PLL_SSC_CONTROL},
};
use qcom_dsi::{
    PhyConfig,
    phy::Lane,
    pll::{Clocks, Spread},
};
use qcom_dsi_model::{PLL_OFFSET, PhyFault, PhyModel, PhyModelConfig};
use sim::{DMA_BASE, Sim};
const CFG: PhyConfig = PhyConfig {
    pads: Lanes::STRAIGHT,
    count: 4,
    lanes: [Lane {
        config: [1, 2, 3, 4],
        tx: 0x44,
        rx: 3,
    }; 5],
    timing: [7; 12],
    external: false,
    timeouts: qcom_dsi::PhyTimeouts::LINUX,
};
const RATE: Clocks = Clocks {
    bit: 1_200_000_000,
    pixel: 200_000_000,
    spread: Some(Spread {
        frequency: 31_500,
        ppm: 5000,
        center: false,
    }),
};
#[test]
fn lane_config() {
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    let mut cfg = CFG;
    cfg.pads = Lanes::new([3, 1, 2, 0]).unwrap();
    cfg.count = 2;
    let mut phy = Phy::new(s.mmio(), cfg).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    s.run(phy.enable(&s)).unwrap();
    let p = s.run(phy.lock(&s, &pll, RATE)).unwrap();
    assert_eq!((p.vco, p.out, p.bit, p.pixel), (1_200_000_000, 0, 1, 6));
    assert_eq!(p.fixed, 31 * 262_144 + 65_536);
    assert_eq!(p.period, 302);
    s.with_device(|m, _| {
        assert_eq!(m.get(LANE_CFG0), 0x28);
        assert_eq!(m.get(LN_LPRX.at(3, 128)), 3);
        assert_eq!(m.get(LN_LPRX), 0);
        assert_eq!(m.pll(PLL_SSC_CONTROL), 2);
        assert_eq!(m.pll(PLL_FRAC_DIV_START_HIGH_1), 1);
    });
    assert_eq!(phy.disable(&s), Err(Error::Device(Fault::Pll)));
    s.run(phy.ulps(&s, true)).unwrap();
    assert_eq!(phy.state(), PhyState::Sleeping);
    s.run(phy.ulps(&s, false)).unwrap();
    s.run(phy.unlock(&s, &pll)).unwrap();
    phy.disable(&s).unwrap();
}
#[test]
fn failures() {
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    s.with_device(|m, _| m.inject(PhyFault::Reference(false)));
    assert!(matches!(
        s.run(phy.enable(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reference,
            ..
        })
    ));
    phy.disable(&s).unwrap();
    s.with_device(|m, _| {
        m.inject(PhyFault::Reference(true));
        m.inject(PhyFault::Unlock);
    });
    s.run(phy.enable(&s)).unwrap();
    assert!(matches!(
        s.run(phy.lock(&s, &pll, RATE)),
        Err(Error::Timeout {
            waiting_for: Wait::Lock,
            ..
        })
    ));
    s.with_device(|m, _| {
        assert_eq!(m.get(PLL_CNTRL), 0);
        m.inject(PhyFault::Stuck);
    });
    assert!(matches!(
        s.run(phy.ulps(&s, true)),
        Err(Error::Timeout {
            waiting_for: Wait::Ulps,
            ..
        })
    ));
    phy.disable(&s).unwrap();
    assert_eq!(
        Clocks { pixel: 0, ..RATE }.plan(),
        Err(Error::Invalid(Invalid::Rate))
    );
}
proptest! {
#[test]
fn divider(bit in any::<u32>(),ratio in 1..40u32,f in any::<u32>()){
let c=Clocks{bit,pixel:bit/ratio,spread:Some(Spread{frequency:f,ppm:3000,center:true})};
if let Ok(p)=c.plan(){
prop_assert_eq!(u64::from(p.vco),(u64::from(bit)*u64::from(p.bit))<<p.out);
prop_assert!((1_000_000_000..=3_500_000_000).contains(&p.vco));
prop_assert!(p.fixed<1<<26);
}
}
}
#[test]
fn futures() {
    let s = hw::NopHal::new();
    let mut phy = Phy::new(hw::testing::ZeroMmio, CFG).unwrap();
    let pll = Window::new(hw::testing::ZeroMmio, PLL_OFFSET);
    {
        let f = phy.enable(&s);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = phy.lock(&s, &pll, RATE);
        hw::testing::assert_send(&f);
        println!("lock {}", size_of_val(&f));
    }
    {
        let f = phy.reset_lanes(&s);
        hw::testing::assert_send(&f);
        println!("reset_lanes {}", size_of_val(&f));
    }
    {
        let f = phy.unlock(&s, &pll);
        hw::testing::assert_send(&f);
        println!("unlock {}", size_of_val(&f));
    }
    {
        let f = phy.ulps(&s, true);
        hw::testing::assert_send(&f);
        println!("ulps {}", size_of_val(&f));
    }
}

#[test]
fn initial_lane_state_and_removal() {
    use hw::Mmio;
    use qcom_dsi::regs::{LANE_STATUS1, PLL_COMMON_STATUS_ONE};
    let cfg = PhyModelConfig {
        stop: 7,
        ..PhyModelConfig::default()
    };
    let sim = Sim::new(PhyModel::new(cfg), DMA_BASE);
    sim.with_device(|phy, _| {
        assert_eq!(phy.config(), &cfg);
        assert_eq!(phy.get(LANE_STATUS1), 7);
        phy.vanish();
    });
    assert_eq!(sim.mmio().read(LANE_STATUS1), u32::MAX);
    assert_eq!(
        Window::new(sim.mmio(), PLL_OFFSET).read(PLL_COMMON_STATUS_ONE),
        u32::MAX
    );
}

#[test]
fn repeated_reset_cancellation_and_timeout() {
    use qcom_dsi::regs::LANE_CTRL3;
    let s = Sim::new(
        PhyModel::new(PhyModelConfig {
            stop: 0,
            ..PhyModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    assert_eq!(s.trace().len(), 0);
    s.run(phy.enable(&s)).unwrap();
    s.with_device(|m, _| m.inject(PhyFault::MissReset(2)));
    {
        let mut reset = core::pin::pin!(phy.reset_lanes(&s));
        assert!(hw::exec::step(reset.as_mut()).is_pending());
    }
    assert_eq!(phy.state(), PhyState::Resetting);
    assert_eq!(phy.resync(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(
        s.run(phy.ulps(&s, true)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        s.run(phy.lock(&s, &Window::new(s.mmio(), PLL_OFFSET), RATE)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(phy.reset_lanes(&s)).unwrap();
    assert_eq!(phy.state(), PhyState::Enabled);
    let pulses: Vec<_> = probe::query::writes(&s.trace(), LANE_CTRL3.offset)
        .map(|(_, v)| v)
        .collect();
    assert_eq!(pulses, [31, 31, 31, 0]);
    let s = Sim::new(
        PhyModel::new(PhyModelConfig {
            stop: 1,
            ..PhyModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    s.run(phy.enable(&s)).unwrap();
    s.with_device(|m, _| m.inject(PhyFault::Stuck));
    assert!(matches!(
        s.run(phy.reset_lanes(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Stop,
            ..
        })
    ));
    assert_eq!(phy.state(), PhyState::Failed);
    assert_eq!(sim::trace::count_writes(&s.trace(), LANE_CTRL3.offset), 11);
    s.with_device(|m, _| assert_eq!(m.get(LANE_CTRL3), 0));
    phy.disable(&s).unwrap();
}

#[test]
fn interrupted_pll_recovery() {
    use qcom_dsi::PllState;
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    s.run(phy.enable(&s)).unwrap();
    for n in 0..=2 {
        s.with_device(|m, _| m.inject(PhyFault::Unlock));
        {
            let mut lock = core::pin::pin!(phy.lock(&s, &pll, RATE));
            assert!(hw::exec::step(lock.as_mut()).is_pending());
            if n > 0 {
                s.advance(CFG.timeouts.bias);
                assert!(hw::exec::step(lock.as_mut()).is_pending());
                if n == 2 {
                    s.advance(CFG.timeouts.lock.limit);
                    assert!(hw::exec::step(lock.as_mut()).is_pending());
                }
            }
        }
        assert_eq!(
            phy.pll_state(),
            if n == 2 {
                PllState::Stopping
            } else {
                PllState::Locking
            }
        );
        assert_eq!(phy.disable(&s), Err(Error::Device(Fault::Pll)));
        assert_eq!(
            s.run(phy.lock(&s, &pll, RATE)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(phy.ulps(&s, true)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(phy.reset_lanes(&s)),
            Err(Error::Invalid(Invalid::State))
        );
        s.run(phy.unlock(&s, &pll)).unwrap();
        assert_eq!(phy.pll_state(), PllState::Idle);
    }
    s.with_device(|m, _| m.inject(PhyFault::Recover));
    s.run(phy.lock(&s, &pll, RATE)).unwrap();
    assert_eq!(phy.pll_state(), PllState::Active);
    {
        let mut stop = core::pin::pin!(phy.unlock(&s, &pll));
        assert!(hw::exec::step(stop.as_mut()).is_pending());
    }
    assert_eq!(phy.pll_state(), PllState::Stopping);
    assert_eq!(phy.disable(&s), Err(Error::Device(Fault::Pll)));
    s.run(phy.unlock(&s, &pll)).unwrap();
    phy.disable(&s).unwrap();
}

#[test]
fn cancelling_lock_then_unlock_keeps_both_bias_edges() {
    use hw::time::ns;
    use qcom_dsi::regs::{CTRL0, PLL_SYSTEM_MUXES};
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    s.run(phy.enable(&s)).unwrap();
    let begin = s.now();
    assert!(s.run_within(ns(100), phy.lock(&s, &pll, RATE)).is_none());
    assert!(s.run_within(ns(125), phy.unlock(&s, &pll)).is_none());
    s.with_device(|m, _| {
        assert_eq!(m.get(CTRL0) & 32, 32);
        assert_eq!(m.pll(PLL_SYSTEM_MUXES), 0xc0);
    });
    assert!(s.run_within(ns(75), phy.unlock(&s, &pll)).is_none());
    s.with_device(|m, _| {
        assert_eq!(m.get(CTRL0) & 32, 0);
        assert_eq!(m.pll(PLL_SYSTEM_MUXES), 0);
    });
    s.run(phy.unlock(&s, &pll)).unwrap();
    assert_eq!(s.now().since(begin), ns(500));
    phy.disable(&s).unwrap();
}

#[test]
fn ignored_writes() {
    use qcom_dsi::PllState;
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    s.run(phy.enable(&s)).unwrap();
    s.with_device(|m, _| m.inject(PhyFault::IgnoreDivider));
    assert_eq!(
        s.run(phy.lock(&s, &pll, RATE)),
        Err(Error::Device(Fault::Clock))
    );
    assert_eq!(phy.pll_state(), PllState::Idle);
    s.with_device(|m, _| m.inject(PhyFault::Recover));
    s.run(phy.lock(&s, &pll, RATE)).unwrap();
    s.with_device(|m, _| m.inject(PhyFault::IgnoreStop));
    assert_eq!(s.run(phy.unlock(&s, &pll)), Err(Error::Device(Fault::Pll)));
    assert_eq!(phy.pll_state(), PllState::Stopping);
    s.with_device(|m, _| m.inject(PhyFault::Recover));
    s.run(phy.unlock(&s, &pll)).unwrap();
    phy.disable(&s).unwrap();
}

proptest! {
    #[test]
    fn live_rates(multiplier in 1_400_000u32..=54_687_500, ratio in 1u32..=15, ppm in 100u16..=10_000, frequency in 10_000u32..=50_000, center in any::<bool>()){
        // Multiples of the pixel divider give representable nominal rates.
        let pixel=multiplier*4;
        let bit=pixel*ratio;
        let request=Clocks{bit,pixel,spread:Some(Spread{center,frequency,ppm})};
        let Ok(plan)=request.plan() else {
            prop_assert!(bit<8_333_334);
            return Ok(());
        };
        let nominal=plan.nominal().unwrap();
        prop_assert_eq!(nominal.bit,bit);
        prop_assert_eq!(nominal.pixel,pixel);
        prop_assert_eq!(nominal.byte,bit/8);
        let sim=Sim::new(PhyModel::default(),DMA_BASE);
        let mut phy=Phy::new(sim.mmio(),CFG).unwrap();
        let pll=Window::new(sim.mmio(),PLL_OFFSET);
        sim.run(phy.enable(&sim)).unwrap();
        sim.run(phy.lock(&sim,&pll,request)).unwrap();
        let active=phy.clock_rates(&pll).unwrap();
        let vco=u64::from(plan.fixed)*38_400_000/(1<<18);
        let expected=vco / (1 << plan.out) / u64::from(plan.bit);
        prop_assert_eq!(u64::from(active.vco),vco);
        prop_assert_eq!(u64::from(active.bit),expected);
        prop_assert_eq!(u64::from(active.byte),expected/8);
        prop_assert_eq!(u64::from(active.pixel),expected/u64::from(ratio));
        prop_assert!(nominal.vco-active.vco<=147);
    }

    #[test]
    fn mux_reflection(vco in 1_000_000_000u32..=3_500_000_000,out in 0u8..4, bit in 1u8..=15, pixel in 1u8..=15, source in 0u8..4){
        let base=RATE.plan().unwrap();
        let plan=qcom_dsi::pll::Plan{vco,out,bit,pixel,source,..base};
        let rates=plan.nominal().unwrap();
        let post=(vco>>out)/u32::from(pixel);
        let divisor=[u32::from(bit),2*u32::from(bit),1,4][usize::from(source)];
        prop_assert_eq!(rates.pixel,post/divisor);
        prop_assert_eq!(rates.bit,vco / ((1<<out)*u32::from(bit)));
    }
}

#[test]
fn cancelled_ulps_requires_quiescence() {
    use qcom_dsi::regs::{LANE_CTRL1, LANE_CTRL2, LANE_CTRL3};
    for phase in 0..=2 {
        let s = Sim::new(PhyModel::default(), DMA_BASE);
        let mut phy = Phy::new(s.mmio(), CFG).unwrap();
        s.run(phy.enable(&s)).unwrap();
        if phase > 0 {
            s.run(phy.ulps(&s, true)).unwrap();
        }
        {
            let mut low_power = core::pin::pin!(phy.ulps(&s, phase == 0));
            assert!(hw::exec::step(low_power.as_mut()).is_pending());
            if phase == 2 {
                s.advance(CFG.timeouts.wake);
                assert!(hw::exec::step(low_power.as_mut()).is_pending());
            }
        }
        assert_eq!(phy.state(), PhyState::Starting);
        assert_eq!(phy.resync(), Err(Error::Invalid(Invalid::State)));
        assert_eq!(s.run(phy.enable(&s)), Err(Error::Invalid(Invalid::State)));
        assert_eq!(phy.disable(&s), Err(Error::Invalid(Invalid::Busy)));
        s.run(phy.settle_ulps(&s)).unwrap();
        phy.disable(&s).unwrap();
        s.with_device(|m, _| {
            for ctrl in [LANE_CTRL1, LANE_CTRL2, LANE_CTRL3] {
                assert_eq!(m.get(ctrl), 0);
            }
        });
        s.run(phy.enable(&s)).unwrap();
        s.run(phy.reset_lanes(&s)).unwrap();
        s.run(phy.ulps(&s, true)).unwrap();
        s.run(phy.ulps(&s, false)).unwrap();
    }
}
