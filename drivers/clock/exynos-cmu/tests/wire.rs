//! Independent small-domain rate oracles.
use exynos_cmu::{id, wire};
use proptest::prelude::*;
proptest! {
    #[test]
    fn ratios(parent in 1_u64..1_000_000_000, hz in 1_u64..1_000_000_000, max in 1_u16..=512){
        let possible=|r:u16|parent/u64::from(r);
        let best=(1..=max).map(|r|possible(r).abs_diff(hz)).min().unwrap();
        let actual=wire::divider(parent,hz,max,false).unwrap();
        prop_assert_eq!(possible(actual).abs_diff(hz),best);
        let min=(1..=max).rev().find(|&r|possible(r)>=hz);
        prop_assert_eq!(wire::divider(parent,hz,max,true),min);
    }
    #[test]
    fn pms(m in 1_u32..1024,p in 1_u32..64,s in 0_u32..8,osc in 1_u32..=100_000_000){
        let word=1<<31|m<<16|p<<8|s;
        let expected=(u64::from(m)*u64::from(osc)/u64::from(p))>>s;
        prop_assert_eq!(wire::pll_rate(osc,word),Some(expected));
    }
    #[test]
    fn descending(hz in 0_u64..500_000_000) {
        let steps=id::VDOUT_CLK_HSI0_USI0_USI.steps();
        let found=wire::lookup(steps,hz);
        prop_assert_eq!(found,steps.iter().filter(|s|u64::from(s.nominal)<=hz).max_by_key(|s|s.nominal).copied());
    }
}
