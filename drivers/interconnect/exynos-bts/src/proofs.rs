use crate::{Latency, Pair, Scenarios, Sci, vote};
#[kani::proof]
fn timeout_limit() {
    let ns: u32 = kani::any();
    let bus1_mhz: u32 = kani::any();
    let lim: u8 = kani::any();
    let t = Latency { ns, bus1_mhz }.threshold(lim);
    assert!(t <= lim && (lim == 0 || t > 0));
}
#[kani::proof]
fn fields() {
    let r: u8 = kani::any();
    let w: u8 = kani::any();
    let p = Pair { read: r, write: w };
    let s = Sci {
        qos: Some(p),
        outstanding: p,
    };
    assert!(s.core().unwrap() <= 15);
    assert_eq!(s.ports() & 0xffff, 0);
    assert_eq!((s.ports() >> 16) as u8, if r == 0 { 255 } else { r });
    assert_eq!((s.ports() >> 24) as u8, if w == 0 { 255 } else { w });
}
#[kani::proof]
#[kani::unwind(5)]
fn priority() {
    let mut s = Scenarios::<4>::new().unwrap();
    let a = usize::from(kani::any::<u8>() & 3);
    let b = usize::from(kani::any::<u8>() & 3);
    s.add(a).unwrap();
    s.add(b).unwrap();
    assert_eq!(s.top(), a.max(b));
    s.release(a).unwrap();
    assert_eq!(s.top(), b);
}
#[kani::proof]
fn clock_vote() {
    let khz: u32 = kani::any();
    match vote::demand(khz) {
        clock::Demand::Off => assert_eq!(khz, 0),
        clock::Demand::Rate(hz) => assert_eq!(hz, 1000 * u64::from(khz)),
        _ => unreachable!(),
    }
}
