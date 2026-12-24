//! Register ordering and surprise removal on every access boundary.
use dsi::link::Lanes;
use hw::{Mmio, Window};
use probe::{Faulty, Removal, audit};
use qcom_dsi::{Error, Phy, PhyState, PllState, regs::PHY};
use qcom_dsi::{
    PhyConfig,
    phy::Lane,
    pll::{Clocks, Spread},
};
use qcom_dsi_model::{PLL_OFFSET, PhyModel};
use sim::{Access, DMA_BASE, Sim};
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

fn run(plan: &Removal) -> (Sim<PhyModel>, Result<(), Error>) {
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut phy = Phy::new(&m, CFG)?;
            let pll = Window::new(&m, PLL_OFFSET);
            phy.enable(&s).await?;
            phy.lock(&s, &pll, RATE).await?;
            phy.clock_rates(&pll)?;
            phy.resync()?;
            phy.reset_lanes(&s).await?;
            phy.ulps(&s, true).await?;
            phy.ulps(&s, false).await?;
            let saved = phy.save(&pll)?;
            phy.unlock(&s, &pll).await?;
            phy.relock(&s, &pll, &saved).await?;
            phy.unlock(&s, &pll).await?;
            phy.lock(&s, &pll, RATE).await?;
            phy.unlock(&s, &pll).await?;
            phy.disable(&s)?;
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
    assert_eq!(audit::fences(&trace, PHY).count(), 0);
    assert_eq!(audit::sync(&trace, PHY).count(), 0);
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

fn firmware(s: &Sim<PhyModel>, cfg: PhyConfig) {
    let mut phy = Phy::new(s.mmio(), cfg).unwrap();
    s.run(phy.enable(s)).unwrap();
    s.run(phy.lock(s, &Window::new(s.mmio(), PLL_OFFSET), RATE))
        .unwrap();
}

/// The window of the controller, which can only reset the PHY.
struct Link<'a>(&'a Sim<PhyModel>);
impl Mmio for Link<'_> {
    fn read8(&self, _: usize) -> u8 {
        unreachable!()
    }
    fn write8(&self, _: usize, _: u8) {
        unreachable!()
    }
    fn read16(&self, _: usize) -> u16 {
        unreachable!()
    }
    fn write16(&self, _: usize, _: u16) {
        unreachable!()
    }
    fn read32(&self, _: usize) -> u32 {
        unreachable!()
    }
    fn write32(&self, offset: usize, value: u32) {
        assert_eq!(offset, 0x12c);
        if value != 0 {
            self.0.with_device(|d, _| d.reset());
        }
    }
}

fn readonly(s: &Sim<PhyModel>, start: usize) {
    assert!(
        s.trace()[start..]
            .iter()
            .all(|a| !matches!(a, Access::Write { .. }))
    );
}

#[test]
fn live_phy_checks_lane_receivers_spread_and_active_gates() {
    use qcom_dsi::regs::{
        CLK_CFG0, LANE_CTRL1, PLL_CNTRL, PLL_SSC_STEPSIZE_LOW_1, RBUF_CTRL, TIMING,
    };
    let cfg = PhyConfig {
        pads: Lanes::new([2, 0, 1, 3]).unwrap(),
        ..CFG
    };
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    firmware(&s, cfg);
    let mut phy = Phy::new(s.mmio(), cfg).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    let start = s.trace().len();
    assert!(
        phy.adopt(
            &s,
            &pll,
            Clocks {
                spread: None,
                ..RATE
            }
        )
        .is_err()
    );
    assert_eq!(phy.adopt(&s, &pll, RATE), RATE.plan());
    assert_eq!(phy.state(), PhyState::Enabled);
    assert_eq!(phy.pll_state(), PllState::Active);
    assert!(phy.adopt(&s, &pll, RATE).is_err());
    readonly(&s, start);
    s.run(phy.ulps(&s, true)).unwrap();
    s.run(phy.ulps(&s, false)).unwrap();
    s.run(phy.unlock(&s, &pll)).unwrap();
    phy.disable(&s).unwrap();

    for (r, bit) in [
        (TIMING.at(11, 4), 1),
        (LANE_CTRL1, 1),
        (CLK_CFG0, 1 << 4),
        (RBUF_CTRL, 1),
        (PLL_CNTRL, 1),
        (PLL_SSC_STEPSIZE_LOW_1.at(1, PLL_OFFSET), 1),
    ] {
        let s = Sim::new(PhyModel::default(), DMA_BASE);
        firmware(&s, cfg);
        let m = s.mmio();
        m.write(r, m.read(r) ^ bit);
        let pll = Window::new(&m, PLL_OFFSET);
        let mut phy = Phy::new(&m, cfg).unwrap();
        let start = s.trace().len();
        assert!(
            matches!(phy.adopt(&s, &pll, RATE), Err(Error::Device(_))),
            "{r:?}"
        );
        assert_eq!(phy.state(), PhyState::Attached);
        assert_eq!(phy.pll_state(), PllState::Idle);
        readonly(&s, start);
        s.run(phy.unlock(&s, &pll)).unwrap();
        phy.disable(&s).unwrap();
    }
}

#[test]
fn firmware_pll_locks_again_with_the_same_rates() {
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    firmware(&s, CFG);
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    // Nothing is known about it but where it is.
    let unknown = PhyConfig {
        timing: [0; 12],
        lanes: [Lane::default(); 5],
        ..CFG
    };
    let mut phy = Phy::new(s.mmio(), unknown).unwrap();
    let before = phy.clock_rates(&pll).unwrap();
    let saved = phy.save(&pll).unwrap();
    assert!(s.run(phy.relock(&s, &pll, &saved)).is_err());
    for _ in 0..2 {
        s.run(phy.unlock(&s, &pll)).unwrap();
        assert!(phy.clock_rates(&pll).is_err());
        assert!(phy.save(&pll).is_err());
        assert_eq!(s.run(phy.relock(&s, &pll, &saved)), Ok(before));
        assert_eq!(phy.pll_state(), PllState::Active);
        assert_eq!(phy.save(&pll), Ok(saved.clone()));
    }
    // After its supply was low only a reset helps, and then all is new.
    s.run(phy.unlock(&s, &pll)).unwrap();
    s.with_device(|d, _| d.sink());
    assert!(s.run(phy.relock(&s, &pll, &saved)).is_err());
    s.run(phy.unlock(&s, &pll)).unwrap();
    s.run(phy.revive(&s, &Link(&s), &saved)).unwrap();
    assert_eq!(s.run(phy.relock(&s, &pll, &saved)), Ok(before));
    assert!(s.run(phy.revive(&s, &Link(&s), &saved)).is_err());
    // All of it is as the firmware had it, spread included.
    assert!(
        Phy::new(s.mmio(), CFG)
            .unwrap()
            .adopt(&s, &pll, RATE)
            .is_ok()
    );
}

#[test]
fn takeover_audit_and_removal() {
    let s = Sim::new(PhyModel::default(), DMA_BASE);
    firmware(&s, CFG);
    let start = s.trace().len();
    let run = |plan: &Removal| {
        let m = Faulty::new(s.mmio(), plan);
        let mut phy = Phy::new(&m, CFG).unwrap();
        let r = phy.adopt(&s, &Window::new(&m, PLL_OFFSET), RATE);
        if r.is_err() {
            assert_eq!(phy.state(), PhyState::Attached);
            assert_eq!(phy.pll_state(), PllState::Idle);
        }
        r
    };
    let plan = Removal::after(u64::MAX);
    assert_eq!(run(&plan), RATE.plan());
    assert_eq!(audit::fences(&s.records(), PHY).count(), 0);
    assert_eq!(audit::sync(&s.records(), PHY).count(), 0);
    println!("{} takeover reads", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(run(&Removal::after(k)), Err(Error::Gone), "k={k}");
    }
    readonly(&s, start);
}
