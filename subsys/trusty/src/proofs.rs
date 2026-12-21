//! Memory object representations.
use super::*;
#[kani::proof]
fn id_words() {
    let id = Id(kani::any());
    let ver: u32 = kani::any();
    let size: u32 = kani::any();
    let [lo, hi, n] = id.compat(ver).args(size);
    assert_eq!(n, size);
    let v = (u64::from(hi) << 32) | u64::from(lo);
    if ver < 4 {
        assert_eq!(v >> 12, (id.0 >> 12) & 0x000f_ffff_ffff);
        assert_eq!(v & 4095, 0)
    } else {
        assert_eq!(v, id.0)
    }
}
#[kani::proof]
fn memory_types() {
    let cache: Cache = kani::any();
    let (mair, attr) = cache.attributes();
    assert_eq!(attr & 3, 0);
    assert_eq!(mair > 4, attr >= 0x20);
    assert_eq!(mair >= 0xee, attr == 0x2c);
}
