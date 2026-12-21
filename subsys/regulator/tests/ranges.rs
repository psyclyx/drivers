//! Compare to direct enumeration and widened arithmetic.
use proptest::prelude::*;
use regulator::{LinearRange, Selection, list_ranges, map_ranges, map_table, ramp_time};

#[test]
fn mixed_fixed_and_variable_ranges_leave_holes() {
    let ranges = [
        LinearRange::new(875_000, 8, 10, 25_000),
        LinearRange::new(975_000, 14, 19, 0),
    ];
    assert_eq!(list_ranges(&ranges, 8), Some(875_000));
    assert_eq!(list_ranges(&ranges, 11), None);
    assert_eq!(list_ranges(&ranges, 19), Some(975_000));
    assert_eq!(
        map_ranges(&ranges, 905_000, 1_000_000),
        Some(Selection {
            selector: 10,
            uv: 925_000
        })
    );
    assert_eq!(
        map_ranges(&ranges, 925_001, 1_000_000),
        Some(Selection {
            selector: 14,
            uv: 975_000
        })
    );
    assert_eq!(map_ranges(&ranges, 925_001, 974_999), None);
}

#[test]
fn reserved_table_entries_and_nonmonotonic_outputs() {
    let table = [0, 3_300_000, 1_800_000, 0, 2_500_000, 1_800_000];
    assert_eq!(map_table(&table, 0, 0), None);
    assert_eq!(
        map_table(&table, 1_700_000, 3_300_000),
        Some(Selection {
            selector: 2,
            uv: 1_800_000
        })
    );
    assert_eq!(map_table(&table, 2_500_001, 3_299_999), None);
}

#[test]
fn invalid_or_overflowing_ranges_are_never_wrapped() {
    assert_eq!(LinearRange::new(1, 2, 1, 2).map(0, u32::MAX), None);
    assert_eq!(
        LinearRange::new(1, 0, u16::MAX, 1).map(65537, u32::MAX),
        None
    );
    let r = LinearRange::new(u32::MAX - 1, 0, 2, 2);
    assert_eq!(r.list(1), None);
    assert_eq!(r.map(u32::MAX, u32::MAX), None);
    assert_eq!(r.restricted(0, 1), None);
    assert_eq!(ramp_time(0, 10, 0), None);
}

proptest! {
    #[test]
    fn map_matches_exhaustive_search(base in any::<u32>(),step in prop_oneof![0..65536u32,any::<u32>()],
        start in 0..256u16,end in 0..256u16,lo in any::<u32>(),hi in any::<u32>()){
        let r=LinearRange::new(base,start,end,step);
        let expected=(start..=end).find_map(|selector|{
            let uv=u32::try_from(u64::from(base)+u64::from(step)*u64::from(selector-start)).ok()?;
            (lo<=uv&&uv<=hi).then_some(Selection{uv,selector})
        });
        prop_assert_eq!(r.map(lo,hi),expected);
    }

    #[test]
    fn nonzero_step_round_trips_any_representable_value(base in any::<u32>(),step in 1..65536u32,
        sel in any::<u16>(),start in any::<u16>()){
        let r=LinearRange::new(base,start,u16::MAX,step);
        if let Some(uv)=r.list(sel){prop_assert_eq!(r.exact(uv),Some(sel));}
    }

    #[test]
    fn slew_delay_is_minimal(a in any::<u32>(),b in any::<u32>(),rate in 1..=u32::MAX){
        let time=ramp_time(a,b,rate).unwrap().as_micros();
        let delta=u128::from(a.abs_diff(b));
        prop_assert!(time*u128::from(rate)>=delta);
        prop_assert!(time==0||(time-1)*u128::from(rate)<delta);
    }
}
