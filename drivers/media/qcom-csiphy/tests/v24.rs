//! CSIPHY 2.4.0: start order, split D-PHY, rate rows, faults, removal.
use csi2::{Lanes, Link, Phy};
use hw::{
    Mmio,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_csiphy::{
    Error, Input, Invalid, State, Unsupported, Wait,
    v24::{Board, Config, Controller, Source, Tuning, cphy_settle, dphy_settle, regs},
};
use qcom_csiphy_model::v24::{Fault, ModelConfig, V24Model};
use sim::{DMA_BASE, Sim};

fn link(phy: Phy, order: &[u8], rate: u64) -> Link {
    Link::new(Lanes::new(phy, order).unwrap(), rate).unwrap()
}
fn source(phy: Phy, order: &[u8], data_rate: u64, settle: u16) -> Source {
    Source {
        input: Input {
            lanes: Lanes::new(phy, order).unwrap(),
            data_rate,
            settle,
        },
        skew: false,
    }
}
fn split() -> Config {
    Config {
        second: Some(source(Phy::Dphy, &[2], 800_000_000, 21)),
        ..Config::new(
            Board::Reference,
            source(Phy::Dphy, &[1, 0], 1_400_000_000, 16),
        )
    }
}
fn trios() -> Config {
    Config::new(
        Board::InfinitiMain,
        source(Phy::Cphy, &[2, 0, 1], 7_980_000_000, 0x11e),
    )
}
fn world() -> Sim<V24Model> {
    Sim::new(V24Model::new(ModelConfig::default()), DMA_BASE)
}

#[test]
fn four_lane_dphy_receives_after_the_release() {
    let s = world();
    let cfg = Config::new(
        Board::Reference,
        source(Phy::Dphy, &[0, 1, 2, 3], 2_500_000_000, 14),
    );
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    assert_eq!(s.records().len(), 0);
    s.run(c.start(&s, 1)).unwrap();
    assert_eq!(c.state(), State::Running);
    let l = link(Phy::Dphy, &[0, 1, 2, 3], 2_500_000_000);
    s.with_device(|m, _| {
        assert_eq!(m.violations(), 0);
        assert!(m.accepts(l, 14));
        assert!(!m.accepts(l, 15));
        assert_eq!(m.word(regs::LANE_ENABLE), 0xd5);
        assert_eq!(m.word(regs::CMN_CTRL0), 2);
    });
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert!(!m.accepts(l, 14));
        assert_eq!(m.word(regs::CMN_CTRL0), 1);
        assert_eq!(m.word(regs::CMN_CTRL6), 0);
        assert_eq!(m.word(regs::LANE_ENABLE), 0);
    });
}

#[test]
fn skew_calibration_words_follow_the_source() {
    for skew in [false, true] {
        let s = world();
        let mut src = source(Phy::Dphy, &[0], 3_000_000_000, 14);
        src.skew = skew;
        let mut c = Controller::new(s.mmio(), Config::new(Board::Reference, src)).unwrap();
        s.run(c.start(&s, 1)).unwrap();
        let want = if skew {
            [0xd7, 0x54, 0xfd, 0x7f]
        } else {
            [0; 4]
        };
        s.with_device(|m, _| {
            for bank in [0, 7] {
                let got = [0x94, 0x5c, 0x60, 0x64].map(|o| m.word(regs::lane(bank, o)));
                assert_eq!(got, want);
            }
        });
    }
}

#[test]
fn two_dphy_sensors_come_and_go_without_a_reset() {
    let s = world();
    let mut c = Controller::new(s.mmio(), split()).unwrap();
    let first = link(Phy::Dphy, &[1, 0], 1_400_000_000);
    let second = link(Phy::Dphy, &[2], 800_000_000);
    assert_eq!(s.run(c.start(&s, 4)), Err(Invalid::Active(4).into()));
    s.run(c.start(&s, 0)).unwrap();
    assert_eq!(c.state(), State::Ready);
    for active in [1, 3, 2, 0, 3] {
        s.run(c.set_active(&s, active)).unwrap();
        assert_eq!(c.active(), active);
        s.with_device(|m, _| {
            assert_eq!(m.accepts(first, 16), active & 1 != 0, "{active}");
            assert_eq!(m.accepts(second, 21), active & 2 != 0, "{active}");
            assert_eq!(m.violations(), 0);
        });
    }
}

#[test]
fn trios_take_their_rate_row_and_status() {
    let s = world();
    let mut c = Controller::new(s.mmio(), trios()).unwrap();
    s.run(c.start(&s, 1)).unwrap();
    s.with_device(|m, _| {
        assert!(m.accepts(link(Phy::Cphy, &[0, 1, 2], 3_500_000_000), 0x11e));
        for bank in [1, 3, 5] {
            // datarate_240_3p5Gsps_infiniti_main
            let got = [0x68, 0x6c, 0x70, 0x74, 0x78, 0x88, 0x8c, 0x90, 0x10, 0x14]
                .map(|o| m.word(regs::lane(bank, o)));
            assert_eq!(got, [0xf1, 0x18, 0, 0, 0x20, 0, 0x65, 2, 0, 0]);
        }
    });
    assert_eq!(c.trio_status(2), Ok(0));
    assert!(c.trio_status(3).is_err());
}

#[test]
fn boards_and_rate_rows() {
    // Spot checks against cam_csiphy_2_4_0_hwreg*.h.
    let t = |b, r| {
        let t = Tuning::for_rate(b, r).unwrap();
        [t.equalizer, t.boost, t.cdr, t.gain, t.pulse]
    };
    let r = Board::Reference;
    assert_eq!(t(r, 182_400_000), [0x38, 0, 0x5f, 0x77, 0x6b]);
    assert_eq!(t(r, 798_000_000), [0x38, 0, 0x5f, 0x77, 0x20]);
    assert_eq!(t(r, 1_596_000_001), [0x38, 0, 0x5f, 0x77, 0x09]);
    assert_eq!(t(r, 3_876_000_000), [0x1d, 0, 0x26, 0x03, 0x09]);
    assert_eq!(t(r, 9_120_000_000), [0x1d, 1, 0x0c, 0x75, 0]);
    assert_eq!(t(r, 13_680_000_000), [0x1b, 2, 0x07, 0x77, 0]);
    assert_eq!(
        t(Board::InfinitiTele, 13_680_000_000),
        [0x26, 2, 0x3f, 0xc7, 0]
    );
    assert!(Tuning::for_rate(r, 13_680_000_001).is_err());
    assert_eq!(
        Board::for_compatible("qcom,csiphy-infinitimain"),
        Some(Board::InfinitiMain)
    );
    assert_eq!(Board::for_compatible("qcom,csiphy-v2.3.0"), None);
}

#[test]
fn split_trios_and_mixed_links_are_refused() {
    let mut cfg = split();
    cfg.second = Some(source(Phy::Cphy, &[1], 1_000_000_000, 9));
    assert_eq!(cfg.plan().unwrap_err(), Unsupported::Mixed.into());
    cfg.first = source(Phy::Cphy, &[0], 1_000_000_000, 9);
    assert_eq!(cfg.plan().unwrap_err(), Unsupported::Mixed.into());
    let mut cfg = split();
    cfg.second = Some(source(Phy::Dphy, &[3], 1_000_000_000, 9));
    assert!(matches!(
        cfg.plan(),
        Err(Error::Invalid(Invalid::Mapping(_)))
    ));
    cfg.second = Some(source(Phy::Dphy, &[2], 1_000_000_000, 256));
    assert!(matches!(
        cfg.plan(),
        Err(Error::Invalid(Invalid::Settle(_)))
    ));
}

#[test]
fn dead_reference_generator_then_recovery() {
    let s = world();
    let mut c = Controller::new(s.mmio(), trios()).unwrap();
    s.with_device(|m, _| m.inject(Fault::DeadRefgen));
    assert!(matches!(
        s.run_within(ms(50), c.start(&s, 1)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Refgen,
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Fault::Recover));
    s.run(c.start(&s, 1)).unwrap();
}

#[test]
fn dropped_enable_write_and_cancelled_start() {
    let s = world();
    let mut c = Controller::new(s.mmio(), trios()).unwrap();
    s.with_device(|m, _| m.inject(Fault::Ignore(regs::LANE_ENABLE)));
    assert!(matches!(
        s.run(c.start(&s, 1)),
        Err(Error::Device(qcom_csiphy::Fault::Lanes { .. }))
    ));
    s.with_device(|m, _| m.inject(Fault::Recover));
    assert!(s.run_within(us(900), c.start(&s, 1)).is_none());
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s, 1)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn status_is_masked_latched_and_acknowledged() {
    let s = world();
    let mut c = Controller::new(s.mmio(), split()).unwrap();
    let irq = c.irq_handle();
    s.run(c.start(&s, 3)).unwrap();
    s.with_device(|m, _| m.inject(Fault::Signal { bank: 2, bits: 4 }));
    assert!(!s.irq_asserted());
    s.with_device(|m, _| m.inject(Fault::Signal { bank: 9, bits: 1 }));
    assert!(s.irq_asserted());
    assert_eq!(c.on_irq(irq.take_irq()), Ok(true));
    assert!(!s.irq_asserted());
    assert_eq!(c.poll(), Ok(false));
    let e = c.take_events();
    assert_eq!((e.status[2], e.status[9]), (4, 1));
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.on_irq(irq.take_irq()), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
}

async fn path<M: Mmio>(s: &Sim<V24Model>, m: M) -> qcom_csiphy::Result<()> {
    let mut c = Controller::new(m, split())?;
    c.start(s, 1).await?;
    c.set_active(s, 3).await?;
    s.with_device(|d, _| {
        d.inject(Fault::Signal {
            bank: 4,
            bits: 0x21,
        });
    });
    c.poll()?;
    c.stop(s).await?;
    let mut c = Controller::new(c.into_inner(), trios())?;
    c.start(s, 1).await?;
    c.trio_status(0)?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(200), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        let map = regs::CSIPHY_V24;
        assert_eq!(audit::fences(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, map).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn audit_and_surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_csiphy 2.4.0 removal sweep over {count} accesses");
    assert!(count > 250);
    for k in 0..=count {
        run(k);
    }
}

#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, split()).unwrap();
    let sizes = [
        measured(c.start(&h, 1)),
        measured(c.set_active(&h, 3)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_csiphy 2.4.0 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

proptest! {
    #[test]
    fn settle_counts_follow_the_formula(rate in 80_000_000u64..6_000_000_000,
        prepare in 0u32..200, preamble in 0u32..2000, timer in 100_000_000u64..=480_000_000) {
        let d = (85 + 6_000_000_000 / rate) * timer / 1_000_000_000;
        prop_assert_eq!(dphy_settle(rate, timer).map(u64::from), Some(d.saturating_sub(10)).filter(|c| *c < 256));
        let c = u64::from(prepare + preamble / 3) * timer / 1_000_000_000;
        prop_assert_eq!(cphy_settle(prepare, preamble, timer).map(u64::from), Some(c.saturating_sub(10)));
        prop_assert_eq!(dphy_settle(0, timer), None);
    }
}
