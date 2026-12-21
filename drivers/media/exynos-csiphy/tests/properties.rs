//! Timing tables, truncation and physical-lane constraints.
use csi2::{Lanes, Link, Phy};
use exynos_csiphy::{Invalid, Plan, Profile, Settle, Timing, Unsupported};
use proptest::prelude::*;

#[test]
fn matches_all_tabulated_process_counts() {
    // FNV-1a over count bytes, descending speed order. Fingerprints from
    // is-hw-settle-{4nm-lpe,5nm-lpp,5nm-lpe}.h, both CSI tables in each.
    let digest = |s: Settle, phy, rate: u16| {
        (80..=rate).rev().step_by(10).fold(0x811c_9dc5_u32, |a, r| {
            (a ^ u32::from(s.cycles(phy, r).unwrap())).wrapping_mul(16_777_619)
        })
    };
    for (s, d, max, c) in [
        (Settle::Lpe4, 0xd168_b4a2, 6000, 0xce13_68c2),
        (Settle::Lpp5, 0x679e_3618, 4500, 0xdf0a_a567),
        (Settle::Lpe5, 0x7491_f082, 4500, 0xaa0c_88fe),
    ] {
        assert_eq!(digest(s, Phy::Dphy, 6500), d);
        assert_eq!(digest(s, Phy::Cphy, max), c);
        assert_eq!(s.cycles(Phy::Cphy, max + 1), Err(Invalid::Rate.into()));
        assert_eq!(s.cycles(Phy::Dphy, 79), Err(Invalid::Rate.into()));
    }
}
#[test]
fn thresholds_and_ceiling_at_submegabit_precision() {
    let l = Lanes::new(Phy::Dphy, &[0]).unwrap();
    let plan = |bps| Plan::new(Profile::Gs54, Link::new(l, bps).unwrap(), Settle::Lpe4);
    assert!(plan(1_499_000_000).unwrap().timing.slow);
    assert_eq!(plan(1_499_000_001).unwrap().timing.word(), 7);
    assert_eq!(plan(6_500_000_001), Err(Invalid::Rate.into()));
    assert_eq!(plan(u64::MAX), Err(Invalid::Rate.into()));
    for (r, delay) in [
        (1499, 0),
        (1500, 3),
        (1999, 3),
        (2000, 2),
        (2999, 2),
        (3000, 1),
        (3999, 1),
        (4000, 0),
    ] {
        let t = plan(r * 1_000_000).unwrap().timing;
        assert_eq!(t.delay, delay);
        assert!(t.deskew);
    }
}
#[test]
fn incompatible_layouts_cannot_accidentally_run() {
    let make =
        |phy, lanes: &[u8]| Link::new(Lanes::new(phy, lanes).unwrap(), 2_000_000_000).unwrap();
    for p in [
        Profile::Gs54,
        Profile::Gs54Split,
        Profile::D51,
        Profile::D52 {
            stepping: 1,
            combo: true,
        },
        Profile::External,
    ] {
        assert_eq!(
            Plan::new(p, make(Phy::Cphy, &[0]), Settle::Lpe4),
            Err(Unsupported::Mode.into())
        );
    }
    assert_eq!(
        Plan::new(
            Profile::Gs54Split,
            make(Phy::Dphy, &[0, 1, 2]),
            Settle::Cycles(8)
        ),
        Err(Invalid::Lanes.into())
    );
    assert_eq!(
        Plan::new(Profile::Dc54, make(Phy::Cphy, &[2, 1]), Settle::Cycles(8)),
        Err(Invalid::Lanes.into())
    );
}

proptest! {
    #[test]
    fn arbitrary_manual_clock_field(r in 1u16..=u16::MAX,n in any::<u8>(),stepping in 0..=3u8){
        let t=Timing::new(Profile::D52{stepping,combo:true},Phy::Dphy,r,Settle::Cycles(n)).unwrap();
        prop_assert_eq!(t.word(),u32::from(n)+if r<1500{256}else{0});
        prop_assert_eq!(t.deskew,!t.slow);
        prop_assert!(t.divider<4);
    }
    #[test]
    fn nominal_counts_use_upper_published_rate(rate in 80u16..=4500,c in any::<bool>()){
        for s in [Settle::Lpe4,Settle::Lpp5,Settle::Lpe5]{
            let phy=if c{Phy::Cphy}else{Phy::Dphy};
            prop_assert_eq!(s.cycles(phy,rate),s.cycles(phy,rate.div_ceil(10)*10));
        }
    }
}
