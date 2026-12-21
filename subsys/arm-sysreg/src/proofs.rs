//! Reject overlap and preserve every field in AArch64 S2 and S3 encodings.
use crate::Register;
#[kani::proof]
fn instruction() {
    let op1: u16 = kani::any();
    let crn: u16 = kani::any();
    let crm: u16 = kani::any();
    let op2: u16 = kani::any();
    let a = Register::s2(op1, crn, crm, op2);
    assert_eq!(a.is_some(), Register::s3(op1, crn, crm, op2).is_some());
    if let Some(v) = a {
        assert_eq!(v.encoding() >> 14, 2);
        assert_eq!(
            v.encoding() | 0x4000,
            Register::s3(op1, crn, crm, op2).unwrap().encoding()
        );
    }
    match Register::s3(op1, crn, crm, op2) {
        Some(r) => {
            let bits = r.encoding();
            assert_eq!(bits >> 14, 3);
            assert_eq!(bits >> 11 & 7, op1);
            assert_eq!(bits >> 7 & 15, crn);
            assert_eq!(bits >> 3 & 15, crm);
            assert_eq!(bits & 7, op2);
        }
        None => assert!(op1 > 7 || crn > 15 || crm > 15 || op2 > 7),
    }
}

#[kani::proof]
fn filter() {
    let x: u64 = kani::any();
    assert_eq!(crate::trace::paused(x) & 3, 0);
    assert_eq!(crate::trace::paused(x) >> 2, x >> 2);
}
