//! Single and paired three-trio sequences. All tuning is synthetic.
use core::time::Duration;
use csi2::{Lanes, Link, Phy};
use exynos_csiphy::{
    Companion, Error, Fault, Invalid, Result, TrioPhase, TrioSetup, TrioTuning, Trios, regs as r,
};
use exynos_csiphy_model::{BIAS, Fault as Inject, ModelConfig, PhyModel, STRIDE, SYSREG, TrioRole};
use hw::{
    Instant, Mmio, Window,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit, query};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimMmio};

const BIAS_WORDS: [u16; 6] = [0x34, 0x12, 0xcd, 0x45, 0x35, 0x31];
const PRIMARY: TrioTuning = TrioTuning {
    general: 0x134,
    analog: [1, 2, 3, 4, 5, 6, 7, 8],
    timing: [14, 42],
    framing: [11, 12, 13],
    recovery: 15,
};
const SHARED: TrioTuning = TrioTuning {
    general: 0x158,
    analog: [10, 11, 12, 13, 14, 15, 16, 17],
    ..PRIMARY
};
const SINGLE: TrioSetup = TrioSetup {
    clock: 0x134,
    tuning: PRIMARY,
    companion: None,
};
const PAIR: TrioSetup = TrioSetup {
    companion: Some(Companion {
        port: 2,
        tuning: SHARED,
        settle: us(483),
    }),
    ..SINGLE
};
const RESET: u32 = 0x8010;
const PORTS: [u8; 4] = [5, 7, 8, 11];
type Model = Window<SimMmio<PhyModel>>;
type Domain<F> = Trios<Model, Model, Model, F, 4>;

fn link() -> Link {
    Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 1_600_000_000).unwrap()
}
fn world() -> Sim<PhyModel> {
    Sim::new(
        PhyModel::new(ModelConfig {
            reset_n: RESET,
            settle: us(15),
        }),
        DMA_BASE,
    )
}
fn domain<F: FnMut(bool) -> core::result::Result<(), i32>>(
    s: &Sim<PhyModel>,
    gate: F,
) -> Domain<F> {
    Trios::new(
        core::array::from_fn(|i| (Window::new(s.mmio(), i * STRIDE), PORTS[i])),
        Window::new(s.mmio(), BIAS),
        Window::new(s.mmio(), SYSREG),
        gate,
        BIAS_WORDS,
    )
    .unwrap()
}
fn ready(s: &Sim<PhyModel>, id: usize, role: TrioRole) -> bool {
    s.with_device(|m, cx| m.trio_ready(cx.now(), id, PORTS[id], role))
}

#[test]
fn staged_filters_and_gates_follow_the_two_resets() {
    let s = world();
    let mut votes = vec![];
    let mut c = domain(&s, |on| {
        votes.push(on);
        Ok(())
    });
    c.prepare(&s, 0, link(), &PAIR).unwrap();
    assert_eq!(c.phase(0), Ok(Some(TrioPhase::Prepared)));
    assert_eq!(c.phase(2), Ok(None));
    assert_eq!(c.active(), 5);
    assert_eq!(c.enable(&s, 0), Err(Invalid::State.into()));
    assert_eq!(s.run(c.stop(&s, 2)), Err(Invalid::State.into()));
    assert_eq!(s.mmio().read32(SYSREG), RESET | 32);
    for (index, tuning) in [(0, PRIMARY), (2, SHARED)] {
        for i in 1..=3 {
            let base = index * STRIDE + i * 0x100;
            s.with_device(|m, _| {
                assert_eq!(m.word(base, r::GNR0), 0);
                assert_eq!(m.word(base, r::GNR1), u32::from(tuning.general));
                for (j, v) in tuning.analog.into_iter().enumerate() {
                    assert_eq!(m.word(base, r::ANA.at(j, 4)), u32::from(v));
                }
                assert_eq!(m.word(base, r::TIME1), u32::from(tuning.timing[1]));
                assert_eq!(m.word(base, r::CDR), u32::from(tuning.recovery));
            });
        }
    }
    s.advance(ms(1));
    c.enable_pair(&s, 0).unwrap();
    assert_eq!(s.mmio().read32(SYSREG), RESET | 32 | 256);
    assert_eq!(c.prepare(&s, 1, link(), &SINGLE), Err(Invalid::Busy.into()));
    assert_eq!(c.enable_pair(&s, 0), Err(Invalid::State.into()));
    assert_eq!(c.enable(&s, 0), Err(Invalid::State.into()));
    assert!(!ready(&s, 2, TrioRole::Companion));
    s.advance(us(15));
    assert!(ready(&s, 2, TrioRole::Companion));
    assert!(!ready(&s, 0, TrioRole::Primary));
    let at = s.now();
    s.run(c.lock(&s, 0)).unwrap();
    assert_eq!(s.now(), at + us(483));
    c.enable(&s, 0).unwrap();
    assert_eq!(c.phase(0), Ok(Some(TrioPhase::Running)));
    assert!(!ready(&s, 0, TrioRole::Primary));
    s.advance(us(15));
    assert!(ready(&s, 0, TrioRole::Primary));
    assert!(!ready(&s, 0, TrioRole::Companion));
    s.run(c.stop(&s, 0)).unwrap();
    assert_eq!(c.active(), 0);
    assert_eq!(c.phase(0), Ok(None));
    assert_eq!(s.mmio().read32(SYSREG), RESET);
    let t = s.records();
    let seq = |off| query::writes(&t, off).map(|(_, v)| v).collect::<Vec<_>>();
    assert_eq!(seq(0x100), [0, 3, 0]);
    assert_eq!(seq(0x200 + 2 * STRIDE), [0, 1, 0]);
    assert_eq!(seq(0), [0x134, 0]);
    assert_eq!(seq(2 * STRIDE), Vec::<u64>::new());
    assert_eq!(seq(SYSREG), [0x8030, 0x8130, 0x8110, 0x8010]);
    assert_eq!(votes, [true, false]);
}

#[test]
fn paired_readiness_requires_continuous_reset_release_and_shared_bias() {
    let s = world();
    let mut c = domain(&s, |_| Ok(()));
    c.prepare(&s, 0, link(), &PAIR).unwrap();
    c.enable_pair(&s, 0).unwrap();
    s.run(c.lock(&s, 0)).unwrap();
    c.enable(&s, 0).unwrap();
    s.advance(us(15));
    assert!(ready(&s, 0, TrioRole::Primary));
    assert!(ready(&s, 2, TrioRole::Companion));
    // Simulate a lost SYSREG bit after lane activation. Restoring
    // its level cannot stand in for a new programming sequence.
    let live = s.mmio().read32(SYSREG);
    s.mmio().write32(SYSREG, live & !(1 << PORTS[2]));
    s.mmio().write32(SYSREG, live);
    assert!(!ready(&s, 2, TrioRole::Companion));
    assert!(ready(&s, 0, TrioRole::Primary));
    s.mmio().write32(BIAS, 23);
    assert!(!ready(&s, 0, TrioRole::Primary));
    s.run(c.stop(&s, 0)).unwrap();
}

#[test]
fn concurrent_single_and_paired_paths_do_not_rebias() {
    let s = world();
    let mut votes = vec![];
    let mut c = domain(&s, |on| {
        votes.push(on);
        Ok(())
    });
    c.prepare(&s, 1, link(), &SINGLE).unwrap();
    assert_eq!(c.enable_pair(&s, 1), Err(Invalid::State.into()));
    assert_eq!(s.run(c.lock(&s, 1)), Err(Invalid::State.into()));
    c.prepare(&s, 0, link(), &PAIR).unwrap();
    assert_eq!(c.phase(1), Ok(Some(TrioPhase::Prepared)));
    assert_eq!(c.phase(0), Ok(Some(TrioPhase::Prepared)));
    c.enable(&s, 1).unwrap();
    c.enable_pair(&s, 0).unwrap();
    s.run(c.lock(&s, 0)).unwrap();
    c.enable(&s, 0).unwrap();
    assert_eq!(c.active(), 7);
    assert_eq!(c.prepare(&s, 3, link(), &PAIR), Err(Invalid::Busy.into()));
    s.run(c.stop(&s, 0)).unwrap();
    c.prepare(&s, 3, link(), &SINGLE).unwrap();
    c.enable(&s, 3).unwrap();
    s.run(c.stop(&s, 3)).unwrap();
    assert!(ready(&s, 1, TrioRole::Primary));
    s.run(c.stop(&s, 1)).unwrap();
    let t = s.records();
    for i in 0..6 {
        assert_eq!(query::count_writes(&t, BIAS + i * 4), 1);
    }
    assert_eq!(votes, [true, false]);
}

#[test]
fn cancelled_lock_and_stop_preserve_the_companion_deadline() {
    for finish in [false, true] {
        let s = world();
        let mut c = domain(&s, |_| Ok(()));
        c.prepare(&s, 1, link(), &PAIR).unwrap();
        c.enable_pair(&s, 1).unwrap();
        let start = s.now();
        assert_eq!(s.run_within(us(57), c.lock(&s, 1)), None);
        assert_eq!(c.phase(1), Ok(Some(TrioPhase::Settling)));
        assert_eq!(c.enable(&s, 1), Err(Invalid::State.into()));
        s.advance(us(8));
        if finish {
            s.run(c.lock(&s, 1)).unwrap();
            c.enable(&s, 1).unwrap();
        } else {
            assert_eq!(s.run_within(us(34), c.stop(&s, 1)), None);
            assert_eq!(c.phase(1), Ok(Some(TrioPhase::Stopping)));
            assert_eq!(s.run(c.lock(&s, 1)), Err(Invalid::State.into()));
            assert_eq!(c.active(), 6);
            assert!(ready(&s, 2, TrioRole::Companion));
        }
        s.run(c.stop(&s, 1)).unwrap();
        assert_eq!(s.now(), start + us(483));
        assert_eq!(c.active(), 0);
    }
}

#[test]
fn preflight_prevents_partial_ownership() {
    let s = world();
    let mut c = domain(&s, |_| panic!());
    let check = |c: &mut Domain<_>, i, l, p: &TrioSetup| c.prepare(&s, i, l, p);
    let invalid = |p: Companion| TrioSetup {
        companion: Some(p),
        ..SINGLE
    };
    for i in [4, 32, usize::MAX] {
        assert_eq!(
            check(&mut c, i, link(), &SINGLE),
            Err(Invalid::Port(i).into())
        );
        assert_eq!(s.run(c.stop(&s, i)), Err(Invalid::Port(i).into()));
        let bad = invalid(Companion {
            port: i,
            ..PAIR.companion.unwrap()
        });
        assert_eq!(check(&mut c, 0, link(), &bad), Err(Invalid::Port(i).into()));
    }
    assert_eq!(check(&mut c, 2, link(), &PAIR), Err(Invalid::Busy.into()));
    assert_eq!(
        check(&mut c, 0, link(), &TrioSetup { clock: 1, ..PAIR }),
        Err(Invalid::Trim.into())
    );
    for settle in [Duration::ZERO, Duration::MAX] {
        let bad = invalid(Companion {
            settle,
            ..PAIR.companion.unwrap()
        });
        assert_eq!(
            check(&mut c, 0, link(), &bad),
            Err(Invalid::Interval.into())
        );
    }
    for bad in [
        Lanes::new(Phy::Cphy, &[0, 1]),
        Lanes::new(Phy::Cphy, &[1, 0, 2]),
        Lanes::new(Phy::Dphy, &[0, 1, 2]),
    ] {
        assert_eq!(
            check(
                &mut c,
                0,
                Link::new(bad.unwrap(), 800_000_000).unwrap(),
                &PAIR
            ),
            Err(Invalid::Lanes.into())
        );
    }
    assert_eq!(s.trace().len(), 0);
}

#[test]
fn retry_power_service_failures_without_reprogramming() {
    let s = world();
    let mut responses = [Err(-1), Ok(()), Err(-2), Ok(())].into_iter();
    let mut c = domain(&s, |_| responses.next().unwrap());
    assert_eq!(
        c.prepare(&s, 0, link(), &PAIR),
        Err(Fault::Power(-1).into())
    );
    assert_eq!(c.active(), 0);
    c.prepare(&s, 0, link(), &PAIR).unwrap();
    c.enable_pair(&s, 0).unwrap();
    assert_eq!(s.run(c.stop(&s, 0)), Err(Fault::Power(-2).into()));
    assert_eq!(s.now(), Instant::ZERO + us(483));
    assert_eq!(c.phase(0), Ok(Some(TrioPhase::Stopping)));
    assert_eq!(c.active(), 1);
    let before = s.trace().len();
    assert_eq!(c.prepare(&s, 2, link(), &SINGLE), Err(Invalid::Busy.into()));
    s.run(c.stop(&s, 0)).unwrap();
    assert_eq!(s.trace().len(), before);
    assert_eq!(c.active(), 0);
}

#[test]
fn failed_programming_retains_both_votes_and_preserves_siblings() {
    for (off, mask) in [
        (BIAS + 12, 1),
        (SYSREG, 32),
        (0x100 + 0x24, 8),
        (2 * STRIDE + 0x200 + 0x9c, 8),
    ] {
        let s = world();
        let mut c = domain(&s, |_| Ok(()));
        s.with_device(|m, _| m.inject(Inject::Stuck(off, mask)));
        assert!(c.prepare(&s, 0, link(), &PAIR).is_err());
        assert_eq!(c.active(), 5);
        assert_eq!(c.phase(0), Ok(Some(TrioPhase::Failed)));
        assert_eq!(c.enable(&s, 0), Err(Invalid::State.into()));
        s.with_device(|m, _| m.inject(Inject::Recover));
        s.run(c.stop(&s, 0)).unwrap();
        assert_eq!(s.mmio().read32(SYSREG), RESET);
        c.prepare(&s, 0, link(), &SINGLE).unwrap();
        c.enable(&s, 0).unwrap();
        s.run(c.stop(&s, 0)).unwrap();
    }
}

#[test]
fn failed_lane_enable_and_failed_shutdown_have_retry_paths() {
    let s = world();
    let mut c = domain(&s, |_| Ok(()));
    c.prepare(&s, 0, link(), &PAIR).unwrap();
    s.with_device(|m, _| m.inject(Inject::Stuck(2 * STRIDE + 0x300, 1)));
    assert!(c.enable_pair(&s, 0).is_err());
    assert!(s.run_within(us(84), c.stop(&s, 0)).is_none());
    assert_eq!(c.active(), 5);
    s.with_device(|m, _| m.inject(Inject::Stuck(2 * STRIDE + 0x100, 1)));
    assert!(s.run(c.stop(&s, 0)).is_err());
    assert_eq!(c.phase(0), Ok(Some(TrioPhase::Failed)));
    assert_eq!(c.active(), 5);
    s.with_device(|m, _| m.inject(Inject::Recover));
    s.run(c.stop(&s, 0)).unwrap();
    assert_eq!(s.now(), Instant::ZERO + us(483));
    assert_eq!(c.active(), 0);
}

#[test]
fn live_reset_is_observed_without_changing_other_owners() {
    let s = world();
    s.mmio().write32(SYSREG, RESET | 256);
    let mut c = domain(&s, |_| Ok(()));
    assert_eq!(
        c.prepare(&s, 0, link(), &PAIR),
        Err(Fault::Reset(RESET | 256).into())
    );
    s.run(c.stop(&s, 0)).unwrap();
    assert_eq!(s.mmio().read32(SYSREG), RESET | 256);
    assert_eq!(query::count_writes(&s.records(), BIAS), 0);
}

#[test]
fn removed_slice_releases_only_after_external_revoke() {
    let s = world();
    let mut c = domain(&s, |_| Ok(()));
    c.prepare(&s, 0, link(), &PAIR).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.enable_pair(&s, 0), Err(Error::Gone));
    assert_eq!(c.active(), 5);
    assert_eq!(c.phase(0), Ok(Some(TrioPhase::Gone)));
    let mark = s.trace().len();
    s.run(c.stop(&s, 0)).unwrap();
    assert_eq!(c.active(), 0);
    assert_eq!(s.trace().len(), mark);
    assert_eq!(c.prepare(&s, 2, link(), &SINGLE), Err(Error::Gone));
}

proptest! {
    #[test]
    fn exactly_the_requested_ports_are_reserved(a in 0usize..5,b in 0usize..5,pair in any::<bool>(),v in any::<u16>()){
        let s=world();
        let mut c=domain(&s,|_|Ok(()));
        let mut setup=SINGLE;
        setup.tuning.analog[4]=v;
        if pair{setup.companion=Some(Companion{port:b,..PAIR.companion.unwrap()});}
        let ok=a<4 && (!pair || (a!=b && b<4));
        prop_assert_eq!(c.prepare(&s,a,link(),&setup).is_ok(),ok);
        if ok {
            prop_assert_eq!(c.active(),(1<<a)|if pair{1<<b}else{0});
            for i in 1..=3{
                let address=STRIDE*a + i*0x100 + r::ANA.at(4,4).offset;
                prop_assert_eq!(s.mmio().read32(address),u32::from(v));
            }
            s.run(c.stop(&s,a)).unwrap();
            prop_assert_eq!(s.mmio().read32(SYSREG),RESET);
        } else {
            prop_assert_eq!(s.trace().len(),0);
            prop_assert_eq!(c.active(),0);
        }
    }
}

async fn path<M: Mmio>(s: &Sim<PhyModel>, mmio: M) -> Result<()> {
    let mut c = Trios::new(
        [
            (Window::new(&mmio, 0), 5),
            (Window::new(&mmio, STRIDE), 7),
            (Window::new(&mmio, 2 * STRIDE), 8),
        ],
        Window::new(&mmio, BIAS),
        Window::new(&mmio, SYSREG),
        |_| Ok(()),
        BIAS_WORDS,
    )?;
    c.prepare(s, 0, link(), &PAIR)?;
    c.enable_pair(s, 0)?;
    c.lock(s, 0).await?;
    c.enable(s, 0)?;
    c.stop(s, 0).await
}

fn run(index: u64) -> u64 {
    let s = world();
    let plan = Removal::after(index);
    let result = s
        .run_within(ms(8), path(&s, Faulty::new(s.mmio(), &plan)))
        .expect("stalled paired PHY");
    if index == u64::MAX {
        result.unwrap();
        let t = s.records();
        for map in [r::SLICE, r::TRIO_BIAS, r::SYSREG] {
            assert_eq!(audit::fences(&t, map).collect::<Vec<_>>(), []);
            assert_eq!(audit::sync(&t, map).collect::<Vec<_>>(), []);
        }
    } else if let Err(error) = result {
        assert_eq!(error, Error::Gone, "at {index}");
    } else {
        assert_eq!(plan.lost_reads(), 0);
    }
    plan.accesses()
}

#[test]
fn paired_removal() {
    let n = run(u64::MAX);
    eprintln!("trio removal sweep over {n} accesses");
    for i in 0..=n {
        run(i);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    let h = NopHal::new();
    let mut c = Trios::new(
        [(ZeroMmio, 1), (ZeroMmio, 2)],
        ZeroMmio,
        ZeroMmio,
        |_| Ok(()),
        BIAS_WORDS,
    )
    .unwrap();
    let lock = {
        let f = c.lock(&h, 0);
        assert_send(&f);
        core::mem::size_of_val(&f)
    };
    let stop = {
        let f = c.stop(&h, 0);
        assert_send(&f);
        core::mem::size_of_val(&f)
    };
    eprintln!("trio lock {lock} B stop {stop} B");
    assert!(lock < 2048 && stop < 2048);
}
