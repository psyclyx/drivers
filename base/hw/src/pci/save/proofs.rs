//! Conventional capability window bounds.
use super::{MSI_MASKABLE, msi_bytes, msi_data, reserve};
#[kani::proof]
fn disjoint_capabilities() {
    let mut used: u64 = kani::any();
    let prior = used;
    let (off, len): (u16, u16) = (kani::any(), kani::any());
    if reserve(&mut used, off, len).is_ok() {
        assert!(off >= 64 && off % 4 == 0 && len > 0 && off + len <= 256);
        assert_eq!(used & prior, prior);
        assert_ne!(used, prior);
        assert!(reserve(&mut used, off, len).is_err());
    } else {
        assert_eq!(used, prior);
    }
}
#[kani::proof]
fn msi_offsets() {
    let flags: u16 = kani::any();
    let n = msi_bytes(flags);
    let d = msi_data(flags);
    assert!(d >= 8 && d % 4 == 0);
    assert!(d + 4 <= n && n <= 24);
    if flags & MSI_MASKABLE != 0 {
        assert!(d + 12 <= n);
    }
}
