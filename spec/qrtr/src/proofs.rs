//! Size and instance representation proofs.
use crate::{Service, padded, peek_size};
#[kani::proof]
fn alignment() {
    let n: usize = kani::any();
    match padded(n) {
        Ok(k) => {
            assert!(n != 0 && k >= n && k - n < 4 && k & 3 == 0);
        }
        Err(_) => assert!(n == 0 || n > u32::MAX as usize || n > usize::MAX - 3),
    }
}
#[kani::proof]
fn compact_size() {
    let mut b = [0u8; 16];
    b[0] = 3;
    b[3] = kani::any();
    let n: u32 = kani::any();
    b[4..8].copy_from_slice(&n.to_le_bytes());
    if let Ok(len) = peek_size(&b) {
        let offset = 16 + usize::from(b[3]);
        assert!(
            len & 3 == 0
                && len > offset
                && len - offset >= n as usize
                && len - offset - (n as usize) < 4
        );
    }
}
#[kani::proof]
fn instance() {
    let id = kani::any();
    let version = kani::any();
    let inst = kani::any();
    if let Some(s) = Service::qmi(id, version, inst) {
        assert!(s.id == id && s.qmi_parts() == (version, inst));
    } else {
        assert!(inst > 0xff_ffff);
    }
}
