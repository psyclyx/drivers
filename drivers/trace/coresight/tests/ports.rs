//! Full-size link masks and release isolation.
use coresight::{PortError, Ports};
use proptest::prelude::*;
#[test]
fn limits() {
    assert_eq!(Ports::<0>::new(1), Err(PortError::Mask));
    assert_eq!(Ports::<33>::new(1), Err(PortError::Mask));
    assert_eq!(Ports::<8>::new(1 << 8), Err(PortError::Mask));
    assert_eq!(Ports::<32>::new(0), Err(PortError::Mask));
    let mut p = Ports::<32>::new(1 << 31).unwrap();
    assert_eq!(p.acquire(32), Err(PortError::Port(32)));
    assert_eq!(p.acquire(0), Err(PortError::Port(0)));
    assert_eq!(p.acquire(31), Ok(true));
    assert_eq!(p.release(31), Ok(true));
    assert_eq!(p.release(31), Err(PortError::Unused));
}
proptest! {
    #[test]fn all_lines(mask in 1u32..=u32::MAX){
        let mut p=Ports::<32>::new(mask).unwrap();
        for i in 0..32{
            prop_assert_eq!(p.acquire(i).is_ok(),mask&(1<<i)!=0);
        }
        prop_assert_eq!(p.enabled(),mask);
        for i in 0..32{
            if mask&(1<<i)!=0{prop_assert!(p.release(i).unwrap());}
        }
        prop_assert_eq!(p.enabled(),0);
    }
}
