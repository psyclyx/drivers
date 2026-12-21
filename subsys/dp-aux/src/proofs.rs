//! Every command emitted from a valid prefix fits its window.
use crate::Window;
fn prove(w: Window, n: usize) {
    let off: usize = kani::any();
    if off < n && w.validate(n).is_ok() {
        let (addr, len) = w.part(off, n - off);
        assert!(len > 0 && len <= 16 && off + len <= n);
        assert!(u64::from(addr) + len as u64 <= 0x10_0000);
        if let Some(width) = w.width {
            assert_eq!(addr, w.base);
            assert!(len <= usize::from(width));
        } else {
            assert_eq!(addr as usize, w.base as usize + off);
        }
    }
}
#[kani::proof]
fn linear() {
    let w = Window::linear(kani::any());
    let n: usize = kani::any();
    assert_eq!(
        w.validate(n).is_ok(),
        n > 0 && w.base < 0x10_0000 && n <= 0x10_0000 - w.base as usize
    );
    prove(w, n);
}
#[kani::proof]
fn fifo() {
    let w = Window::fifo(kani::any(), kani::any());
    prove(w, kani::any());
}
