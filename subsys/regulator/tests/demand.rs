//! Constraint validation and low-power transitions.
use proptest::prelude::*;
use regulator::demand::Demand;

#[test]
fn independent_fields() {
    assert_eq!(Demand::OFF.relaxed(), Demand::OFF);
    assert_eq!(Demand::ON.relaxed(), Demand::ON);
    let mut vote = Demand {
        voltage: Some((0, 0)),
        ..Demand::ON
    };
    assert!(!vote.valid());
    vote.voltage = Some((0, 1));
    assert!(vote.valid());
    assert_eq!(vote.relaxed(), vote);
    vote.load_ua = Some(u32::MAX);
    vote.enabled = false;
    let low = vote.relaxed();
    assert_eq!(low.load_ua, Some(0));
    assert!(!low.enabled);
}

proptest! {
    #[test]
    fn relaxation_never_raises_the_demand(
        enabled:bool, voltage:Option<(u32,u32)>, load_ua:Option<u32>
    ) {
        let request=Demand {enabled,voltage,load_ua};
        prop_assert_eq!(request.valid(),voltage.is_none_or(|(lo,hi)|lo<=hi && hi>0));
        let low=request.relaxed();
        prop_assert_eq!(low.enabled,enabled);
        prop_assert_eq!(low.voltage,voltage.map(|(_,hi)|(0,hi)));
        prop_assert_eq!(low.load_ua,load_ua.map(|_|0));
        prop_assert_eq!(low.relaxed(),low);
    }
}
