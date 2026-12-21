//! Independent rate, timing and register-packing oracles.
use dsi::Traffic;
use dsi_model::LINK;
use exynos_dsim::{
    Mode, Pms, Timing,
    clock::{cycles, escape, index, timing},
    io::payload_word,
    timing::{compressed_width, guard, underrun},
};
use proptest::prelude::*;
#[test]
fn reference_points() {
    let p = Pms::with_divider(24_576_000, 1368, 1).unwrap();
    assert_eq!(
        p,
        Pms {
            p: 1,
            m: 111,
            s: 2,
            k: 0x5400
        }
    );
    assert_eq!(p.rate(24_576_000), Ok(1_368_000_000));
    assert_eq!(cycles(1490), Ok([59, 23, 6, 70, 58, 10, 71, 44, 9]));
    assert_eq!(cycles(1500), Ok([6, 24, 6, 6, 6, 10, 6, 5, 9]));
    assert_eq!(escape(1368, 20), Ok((5, 17)));
    assert_eq!(escape(2464, 7), Ok((22, 7)));
    assert_eq!(timing(1368, 17, true), Ok([0x1290, 0x1536, 0x842, 5, 425]));
    assert_eq!(
        timing(1368, 17, false),
        Ok([0x1290, 0x836, 0x843, 0x30, 425])
    );
    assert!(escape(0, 0).is_err());
    assert!(guard(1, 0).is_err());
    assert!(guard(2500, 1).is_err());
    for n in [80, 106, 499, 908, 1249, 1499, 1501, 2500] {
        assert!(Pms::calculate(24_576_000, n).is_ok());
    }
}
proptest! {
    #[test]
    fn fractional_pll(rate in 80u16..=2500,input in prop::sample::select(vec![19_200_000u32,24_000_000,24_576_000,26_000_000])){
        let pll=Pms::calculate(input,rate).unwrap();
        let actual=pll.rate(input).unwrap();
        let goal=u64::from(rate)*1_000_000;
        let scale=u64::from(pll.p)<<pll.s;
        prop_assert!(actual.abs_diff(goal)<=u64::from(input)/(65536*scale)+1);
        prop_assert!((3300..=6600).contains(&(u32::from(rate)<<pll.s)));
        let expected=2f64*f64::from(input)*(f64::from(pll.m)+f64::from(pll.k)/65536.0)/f64::from(pll.p)/f64::from(1u32<<pll.s);
        prop_assert_eq!(u32::try_from(actual).map(f64::from).ok(),Some(expected.round()));
    }
    #[test]
    fn escape_and_bins(rate in 0u16..3000,cap in 0u8..24){
        let idx=(80..=2500u16).step_by(10).position(|n|n>=rate).filter(|_|rate>=80);
        prop_assert_eq!(idx,index(rate));
        // Linux starts at the integral clock ratio. A smaller divider can
        // have the same truncated MHz yet run the lane too fast.
        let initial=(rate/16/u16::from(cap.max(1))).max(1);
        let want=(initial..=255).find_map(|d|{
            let mhz=rate/16/d;
            if idx.is_some()&&(7..=20).contains(&cap)&&(7..=u16::from(cap)).contains(&mhz){Some((d,mhz))}else{None}
        });
        prop_assert_eq!(escape(rate,cap).ok().map(|(d,n)|(u16::from(d),u16::from(n))),want);
    }
    #[test]
    fn compression_and_guard(slice in any::<u16>(),hs in 80u16..2500,hz in 20u32..240){
        let words=u32::from(slice).div_ceil(3);
        prop_assert_eq!(compressed_width(slice),words.next_multiple_of(4));
        let early=u32::from(hs)*9500/(16*hz);
        let late=u32::from(hs)*11000/(16*hz);
        prop_assert_eq!(guard(hs,hz).ok(),(late<=65535).then_some(early<<16|late));
    }
    #[test]
    fn arbitrary_link(clk in any::<u32>(),total in any::<u16>(),active in any::<u16>(),idle in any::<u16>(),variation in any::<u8>(),lanes in any::<u8>(),bitrate in any::<u16>()){
        let mut l=LINK;l.traffic=Traffic::Command;l.lanes=lanes;l.mode.clock_khz=clk;l.mode.hdisplay=active;l.mode.htotal=total;
        let mode=Mode{te_idle_us:idle,te_variation:variation,..Mode::new(l)};
        let _=underrun(mode,bitrate,l.mode.vrefresh());
        if let Ok(t)=Timing::calculate(mode,bitrate){
            prop_assert!((1..=4).contains(&lanes));prop_assert!(active<=total);prop_assert_eq!(t.threshold,u32::from(active));
        }
    }
    #[test]
    fn little_endian_word(bytes in prop::collection::vec(any::<u8>(),0..9)){
        let expected=bytes.iter().take(4).rev().fold(0u32,|v,&b|v<<8|u32::from(b));
        prop_assert_eq!(payload_word(&bytes),expected);
    }
}
