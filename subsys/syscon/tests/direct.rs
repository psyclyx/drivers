//! Raw payload and status semantics.
use hw::{ArrayMmio, Kind, Reg};
use proptest::prelude::*;
use syscon::{Direct, Syscon};
#[test]
fn presence() {
    let mut b = Direct::new(ArrayMmio::<2>::new(), 7);
    let r = Reg::new(0);
    b.write(r, u32::MAX).unwrap();
    assert_eq!(b.read(r), Ok(u32::MAX));
    assert_eq!(b.status(r), Err(Kind::Gone));
    for n in [1, 2, 3, 4, 7, usize::MAX - 3, usize::MAX] {
        let bad = Reg::new(n);
        assert!(b.read(bad).is_err());
        assert!(b.write(bad, 0).is_err());
        assert!(b.update(bad, 0, 0).is_err());
    }
    assert_eq!(().read(r), Err(Kind::Unsupported));
}
proptest! {
    #[test]
    fn change(old in any::<u32>(), mask in any::<u32>(), bits in any::<u32>()){
        let mut b=Direct::new(ArrayMmio::<2>::new(),8);
        let r=Reg::new(4);
        b.write(r,old).unwrap();
        b.update(r,mask,bits).unwrap();
        let result=b.read(r).unwrap();
        prop_assert_eq!(result,old ^ ((old ^ bits) & mask));
        prop_assert_eq!(b.read(Reg::new(0)),Ok(0));
    }
}
