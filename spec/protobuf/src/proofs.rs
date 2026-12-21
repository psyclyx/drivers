//! Integer, header and buffer invariants.
use crate::{
    Decoder, Error, MAX_FIELD, Value, Writer, encode_varint, unzigzag, varint, varint_len, zigzag,
};

#[kani::proof]
fn zigzag_bijection() {
    let value: i64 = kani::any();
    assert_eq!(unzigzag(zigzag(value)), value);
    let encoded: u64 = kani::any();
    assert_eq!(zigzag(unzigzag(encoded)), encoded);
}
#[kani::proof]
#[kani::unwind(11)]
fn varint_bijection() {
    let value: u64 = kani::any();
    let mut bytes = [0; 10];
    let n = encode_varint(&mut bytes, value).unwrap();
    assert!((1..=10).contains(&n));
    assert_eq!(varint(&bytes), Ok((value, n)));
}
#[kani::proof]
#[kani::unwind(11)]
fn decode_arbitrary_varint() {
    let bytes: [u8; 10] = kani::any();
    if let Ok((value, n)) = varint(&bytes) {
        assert!((1..=10).contains(&n));
        assert!(varint_len(value) <= n);
        assert!(bytes[n - 1] < 128);
        if n == 10 {
            assert!(bytes[9] <= 1);
        }
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn malformed_field_progress() {
    let data: [u8; 5] = kani::any();
    let mut decoder = Decoder::new(&data);
    if let Ok(f) = decoder.next().unwrap() {
        assert!(decoder.remaining().len() < data.len());
        assert!(f.number > 0 && f.number <= MAX_FIELD);
    } else {
        assert!(decoder.remaining().is_empty());
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn fragment_size_prefix() {
    let n: u8 = kani::any();
    kani::assume(n < 128);
    let data = [10, n, 3, 4, 5];
    let mut decoder = Decoder::new(&data);
    let result = decoder.next().unwrap();
    assert_eq!(result.is_ok(), n <= 3);
    if let Ok(f) = result {
        assert_eq!(f.value.bytes().unwrap().len(), n as usize);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn transactional_fixed32() {
    let mut data = [0; 7];
    let n: usize = kani::any();
    kani::assume((2..=7).contains(&n));
    let mut w = Writer::new(&mut data[..n]);
    w.boolean(1, true).unwrap();
    let written = w.fixed32(2, kani::any());
    if n < 7 {
        assert_eq!(written, Err(Error::Capacity));
        assert_eq!(w.bytes_written(), &[8, 1]);
    } else {
        assert!(written.is_ok());
        assert_eq!(w.len(), 7);
    }
}
#[kani::proof]
fn boolean_strict() {
    let n: u64 = kani::any();
    let result = Value::Varint(n).boolean();
    assert_eq!(result.is_ok(), n <= 1);
    if let Ok(value) = result {
        assert_eq!(u64::from(value), n);
    }
}
