//! NFC and secure element ownership.
use nfc::{
    Domains,
    Endpoint::{Controller, Element},
    Error, Package,
};
use proptest::prelude::*;
#[test]
fn reset_retry() {
    let mut package = Package::new(Domains::Shared);
    package.claim(Controller).unwrap();
    package.claim(Element).unwrap();
    assert_eq!(package.reset(Controller).err(), Some(Error::Busy));
    assert_eq!(package.release(Element), Ok(true));
    assert!(package.reset(Controller).is_ok());
    assert_eq!(package.check(Controller), Err(Error::Reset(Controller)));
    assert_eq!(package.claim(Element), Err(Error::Reset(Controller)));
    package.reset(Controller).unwrap().complete();
    assert_eq!(package.release(Controller), Ok(false));
}
#[test]
fn separate_domains() {
    let mut package = Package::new(Domains::Separate);
    package.claim(Controller).unwrap();
    package.route(true).unwrap();
    assert_eq!(package.claim(Element), Err(Error::Busy));
    assert_eq!(package.reset(Controller).err(), Some(Error::Busy));
    package.route(false).unwrap();
    package.claim(Element).unwrap();
    package.reset(Element).unwrap().complete();
    package.check(Controller).unwrap();
    assert_eq!(package.retain(Element), Ok(true));
    assert_eq!(package.release(Controller), Ok(true));
    assert_eq!(package.release(Element), Ok(false));
}
proptest! {
    #[test]
    fn ownership(sequence in proptest::collection::vec(0u8..8,0..80),separate in any::<bool>()){
        let mut p=Package::new(if separate{Domains::Separate}else{Domains::Shared});
        for event in sequence {
            let side=if event&1==0{Controller}else{Element};
            let before=(p.claimed(Controller),p.claimed(Element),p.routed(),p.resetting());
            let op=match event/2 {
                0=>p.claim(side),
                1=>p.release(side).map(|_|()),
                2=>p.route(event&1!=0),
                _=>p.reset(side).map(nfc::Reset::complete),
            };
            if op.is_err(){
                prop_assert_eq!(before,(p.claimed(Controller),p.claimed(Element),p.routed(),p.resetting()));
            }
            prop_assert_eq!(p.claimed(Controller)||p.claimed(Element),p.powered());
            if p.routed(){
                prop_assert!(p.claimed(Controller)&&!p.claimed(Element));
            }
        }
    }
}
