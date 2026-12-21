//! Allocation geometry.
use crate::pool;
#[kani::proof]
fn allocation_rounds_up_without_wrap() {
    let bytes: usize = kani::any();
    let result = pool::rounded(bytes, 4096);
    if let Some(n) = result {
        assert!(n >= bytes && n - bytes < 4096);
        assert!(n != 0 && n % 4096 == 0);
    } else {
        assert!(bytes == 0 || bytes > usize::MAX - 4095)
    }
}
