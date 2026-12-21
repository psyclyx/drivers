//! Current and voltage grants checked with wider counters.
use charger::{
    Load, Point,
    secondary::{Feed, Grant, Role, Sense, Supply},
};
use proptest::prelude::*;
const FEED: Feed = Feed {
    supply: Supply::Pps,
    point: Point {
        uv: 8_600_000,
        ua: 3_000_000,
    },
};
const LIMIT: Load = Load {
    float_uv: 4_300_000,
    input_ua: 2_800_000,
    charge_ua: 4_700_000,
};
const PRIMARY: Load = Load {
    float_uv: 4_290_000,
    input_ua: 1_000_000,
    charge_ua: 1_500_000,
};
#[test]
fn battery_and_system() {
    let a = Grant::split(Role::Battery, FEED, LIMIT, PRIMARY).unwrap();
    let b = Grant::split(Role::System, FEED, LIMIT, PRIMARY).unwrap();
    assert_eq!(a.primary(), PRIMARY);
    assert_eq!(
        a.remaining(),
        Load {
            input_ua: 1_800_000,
            charge_ua: 3_200_000,
            ..LIMIT
        }
    );
    assert_eq!(b.remaining().charge_ua, 0);
    assert!(!a.allows(b.remaining()));
    assert!(!b.allows(a.remaining()));
    assert!(b.allows(b.remaining()));
    assert_eq!(Grant::split(Role::Battery, FEED, LIMIT, LIMIT), None);
}
#[test]
fn external_sense() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut path = None;
    let mut callback = |v| {
        path = v;
        Ok(())
    };
    h.run(callback.select(&mut (), &h, Some(Role::Parallel)))
        .unwrap();
    assert_eq!(path, Some(Role::Parallel));
}
proptest! {
    #[test]
    fn split_cannot_exceed_either_budget(input in any::<u32>(),charge in any::<u32>(),
        draw in any::<u32>(),primary in any::<u32>(),extra in any::<u32>(),secondary in any::<u32>()){
        let feed=Feed{point:Point{uv:5_000_000,ua:u32::MAX},..FEED};
        let budget=Load{charge_ua:charge,input_ua:input,..LIMIT};
        let main=Load{charge_ua:primary,input_ua:draw,..PRIMARY};
        let result=Grant::split(Role::Parallel,feed,budget,main);
        prop_assert_eq!(result.is_some(),charge>primary&&input>draw);
        if let Some(g)=result{
            let actual=Load{charge_ua:secondary,input_ua:extra,..PRIMARY};
            prop_assert_eq!(g.allows(actual),extra>0&&secondary>0&&u64::from(draw)+u64::from(extra)<=u64::from(input)
                &&u64::from(primary)+u64::from(secondary)<=u64::from(charge));
        }
    }
}
