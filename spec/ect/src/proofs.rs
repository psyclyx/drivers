//! Checked extent and offset arithmetic.
use crate::directory::{Form, Index};
use crate::read::{Read, padded, span};
#[kani::proof]
fn strings() {
    let n: usize = kani::any();
    if let Ok(width) = padded(n) {
        assert!(width > n && width - n <= 4 && width % 4 == 0);
    } else {
        assert!(n > usize::MAX - 4);
    }
}
#[kani::proof]
fn product() {
    let a = u32::from(kani::any::<u16>()) as usize;
    let b = u32::from(kani::any::<u16>()) as usize;
    let n = span(a, b).unwrap();
    assert_eq!(n, a * b);
    if let Ok(bytes) = span(n, 8) {
        assert!(bytes >= n);
        assert_eq!(bytes / 8, n);
    }
}
#[kani::proof]
fn bounds() {
    let bytes: [u8; 16] = kani::any();
    let mut src = Read(&bytes);
    let n: usize = kani::any();
    let result = src.take(n);
    assert_eq!(result.is_ok(), n <= 16);
    if let Ok(part) = result {
        assert_eq!(part.len(), n);
        assert_eq!(src.0.len(), 16 - n);
    } else {
        assert_eq!(src.0.len(), 16);
    }
}

#[kani::proof]
fn matrix_indices() {
    let bytes: [u8; 24] = kani::any();
    let data = Read(&bytes).matrix(2, 3).unwrap();
    let r: usize = kani::any();
    let c: usize = kani::any();
    let value = data.get(r, c);
    assert_eq!(value.is_ok(), r < 2 && c < 3);
    if let Ok(v) = value {
        let i = 4 * (3 * r + c);
        assert_eq!(
            v.to_le_bytes(),
            [bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]]
        );
    }
}
/// A record that starts behind the directory and inside the block runs to
/// the block's end. The twelve offsets that do are taken one by one.
#[kani::proof]
#[kani::unwind(14)]
fn block_boundaries() {
    let mut block = [0u8; 32];
    for n in 20u8..32 {
        block[16] = n;
        let index = Index::new(&block, Read(&block[12..]), 1, Form::Narrow).unwrap();
        let record = index.numeric(0).unwrap();
        assert_eq!(record.0.len(), 32 - usize::from(n));
    }
}
/// Any other offset is refused.
#[kani::proof]
#[kani::unwind(3)]
fn offsets_outside_the_block() {
    let mut block = [0u8; 32];
    let n: u32 = kani::any();
    kani::assume(!(20..32).contains(&n));
    block[16..20].copy_from_slice(&n.to_le_bytes());
    assert!(Index::new(&block, Read(&block[12..]), 1, Form::Narrow).is_err());
}
