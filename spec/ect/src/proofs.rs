//! Checked extent and offset arithmetic.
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
#[kani::proof]
#[kani::unwind(3)]
fn block_boundaries() {
    use crate::directory::{Form, Index};
    let mut parent = [0u8; 32];
    let n: u32 = kani::any();
    parent[16..20].copy_from_slice(&n.to_le_bytes());
    let index = Index::new(&parent, Read(&parent[12..]), 1, Form::Narrow);
    assert_eq!(index.is_ok(), (20..32).contains(&n));
    if let Ok(i) = index {
        let slice = i.numeric(0).unwrap();
        assert_eq!(slice.0.len(), 32 - n as usize);
    }
}
