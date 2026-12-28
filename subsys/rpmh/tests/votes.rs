//! Bandwidth packing and the reference endpoint.
use proptest::prelude::*;
use rpmh::{
    Command, Rpmh, Set,
    bcm::{COMMIT, VALID, Vote},
};
use rpmh_model::Model;
#[test]
fn packs_like_linux() {
    // BCM_TCS_CMD(commit, valid, x, y) worked by hand.
    let v = Vote { x: 3, y: 5 };
    assert_eq!(v.encode(true), 0x6000_c005);
    assert_eq!(v.encode(false), 0x2000_c005);
    assert_eq!(Vote::default().encode(true), COMMIT);
    assert_eq!(Vote::default().arbitrated(), COMMIT | VALID);
}
#[test]
fn sets_stay_apart() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut m = Model::default();
    let r = &mut m;
    h.run(async {
        r.write(&h, Set::Sleep, &[Command::new(1, 0)]).await?;
        r.write(&h, Set::Active, &[Command::new(1, 7)]).await?;
        r.batch(
            &h,
            Set::Wake,
            &[Command::new(2, 1), Command::new(3, 1)],
            &[1, 1],
        )
        .await?;
        r.post(&h, &[Command::new(1, 4)]).await
    })
    .unwrap();
    assert_eq!(m.active(1), Some(4));
    assert_eq!(m.kept(Set::Sleep, 1), Some(0));
    assert_eq!(m.kept(Set::Wake, 1), Some(4));
    assert_eq!(m.kept(Set::Wake, 3), Some(1));
    m.invalidate();
    assert_eq!(m.kept(Set::Wake, 3), None);
    m.autonomous = true;
    assert_eq!(
        h.run(m.post(&h, &[Command::new(1, 4)])),
        Err(hw::Kind::Invalid)
    );
}
proptest! {
    #[test]
    fn unpack(x in 0u64..0x8000, y in 0u64..0x8000) {
        let v = Vote::decode(Vote { x, y }.encode(true));
        prop_assert_eq!((v.x, v.y), (x.min(0x3fff), y.min(0x3fff)));
    }
}
