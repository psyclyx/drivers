//! Samsung register service wire format.
use proptest::prelude::*;
use smccc::exynos::Access;
#[test]
fn frames() {
    let op = 0x8200_0504;
    assert_eq!(Access::read(0xf010).frame(), [op, 0xf010, 0, 0, 0, 0, 0, 0]);
    assert_eq!(
        Access::write(0xf010, 1 << 31).frame(),
        [op, 0xf010, 1, 1 << 31, 0, 0, 0, 0]
    );
    assert_eq!(
        Access::update(0xf010, 15, 5).frame(),
        [op, 0xf010, 2, 15, 5, 0, 0, 0]
    );
    for (i, v) in [
        (0, 0),
        (1, 1),
        (1, 1 << 32),
        (2, 3),
        (3, 4),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 8),
    ] {
        let mut r = Access::read(0).frame();
        r[i] = v;
        assert_eq!(Access::decode(r), None);
    }
}
proptest! {
    #[test]
    fn words(address:u32,a:u32,b:u32){
        for cmd in [Access::read(address),Access::write(address,a),Access::update(address,a,b)]{
            prop_assert_eq!(Access::decode(cmd.frame()),(address%4==0).then_some(cmd));
        }
    }
}
