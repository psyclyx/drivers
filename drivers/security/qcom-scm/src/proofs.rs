//! Frame and continuation invariants.
use super::wire;
use hw::BusAddr;
use scm::{Arg, Request, service::PAS_INIT_IMAGE};
use smccc::Width;
#[kani::proof]
fn reentry_keeps_arguments() {
    let r: [u64; 8] = kani::any();
    let result: [u64; 8] = kani::any();
    let a = wire::continuation(r, &result);
    let i: u8 = kani::any();
    kani::assume(i < 8);
    let j = i as usize;
    if j == 0 {
        assert_eq!(a[0], 1)
    } else if j == 6 {
        assert_eq!(a[6], result[6])
    } else {
        assert_eq!(a[j], r[j]);
    }
}
#[kani::proof]
#[kani::unwind(11)]
fn indirect_pointer_never_truncates() {
    let addr: u64 = kani::any();
    let req = Request::new(PAS_INIT_IMAGE, [Arg::Value(0); 5]);
    if let Ok(a) = wire::frame(&req, Width::Smc32, BusAddr(addr)) {
        assert_eq!(a[5], addr);
        assert_eq!(addr & 7, 0);
        assert!(addr <= u64::from(u32::MAX) - (wire::EXT_BYTES as u64 - 1));
    }
}
#[kani::proof]
fn service_status_is_separate() {
    let r: [u64; 8] = kani::any();
    if let Ok(reply) = wire::decode(&r, Width::Smc64) {
        assert_eq!(r[0], 0);
        assert_eq!(reply.0, [r[1], r[2], r[3]]);
    }
}
