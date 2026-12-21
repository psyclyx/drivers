use crate::{Product, wire};
#[kani::proof]
fn product_masks() {
    let x: u32 = kani::any();
    if let Ok(p) = Product::decode(x) {
        assert_eq!(p as u32, x & 0xffff_f000);
        assert!(p.raw_len() <= 86 && p.hpm_len() <= 64);
    }
}
#[kani::proof]
fn cell_bounds() {
    let offset: u32 = kani::any();
    let len: usize = kani::any();
    let span: u32 = kani::any();
    if wire::readable(span, offset, len) && len != 0 {
        assert!(len <= 64);
        let end = offset + len as u32;
        assert!(end <= span);
        assert!(
            (end <= 12)
                || (offset >= 16 && end <= 20)
                || (offset >= 0x9000 && end <= 0x9040)
                || (offset >= 0xa000 && end <= 0xa040)
                || (offset >= 0xc300 && end <= 0xc320)
        );
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn printable_lot() {
    let id: u64 = kani::any();
    let code = wire::lot_code(id);
    assert_eq!(code.is_none(), id >> 42 & 3 == 3);
    if let Some(bytes) = code {
        for c in bytes {
            assert!(c.is_ascii_digit() || c.is_ascii_uppercase());
        }
    }
}
