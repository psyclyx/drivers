//! Max aggregation, withdrawals and failed levels.
use hw::{Kind, NopHal, hal::block_on};
use proptest::prelude::*;
use regulator::{FixedLevel, Level, Manager};
#[test]
fn recover() {
    let mut supply = FixedLevel(15);
    let mut votes = Manager::<2>::new();
    assert!(votes.port(&mut supply, 2).is_none());
    for (client, level, result) in [
        (1, 14, Ok(())),
        (0, 4, Ok(())),
        (0, 16, Err(Kind::Unsupported)),
        (1, 0, Err(Kind::Invalid)),
    ] {
        let mut port = votes.port(&mut supply, client).unwrap();
        assert_eq!(
            block_on(port.level(&mut (), &NopHal, level), || panic!()),
            result
        );
    }
    assert!(votes.pending());
    assert_eq!(votes.requested(0), Some(4));
    assert_eq!(votes.demand(), 14);
    block_on(votes.recover(&mut supply, &mut (), &NopHal), || panic!()).unwrap();
    assert!(!votes.pending());
    block_on(
        votes
            .port(&mut supply, 1)
            .unwrap()
            .level(&mut (), &NopHal, 0),
        || panic!(),
    )
    .unwrap();
    assert_eq!(votes.demand(), 4);
}
proptest! {
    #[test]
    fn levels(changes in prop::collection::vec((0usize..5,0u16..128),1..80)){
        let mut supply=FixedLevel(127);
        let mut votes=Manager::<5>::new();
        let mut levels=[0u16;5];
        for (id,level) in changes{
            let mut port=votes.port(&mut supply,id).unwrap();
            block_on(port.level(&mut (),&NopHal,level),||panic!()).unwrap();
            levels[id]=level;
            prop_assert_eq!(votes.demand(),levels.into_iter().max().unwrap());
        }
    }
}
