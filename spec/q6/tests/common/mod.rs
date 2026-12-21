//! Check payload boundaries independently of the encoder.
use q6::{Command, Encoded, Error};
pub(crate) fn encode(c: &impl Command) -> (Encoded, Vec<u8>) {
    let mut data = [0xcd; 512];
    let result = c.encode(&mut data).unwrap();
    assert!(data[result.len..].iter().all(|&byte| byte == 0xcd));
    let mut exact = vec![0x5a; result.len];
    assert_eq!(c.encode(&mut exact), Ok(result));
    assert_eq!(exact, data[..result.len]);
    if let Some(n) = result.len.checked_sub(1) {
        assert_eq!(c.encode(&mut data[..n]), Err(Error::Short));
    }
    (result, exact)
}
pub(crate) fn words(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|n| n.to_le_bytes()).collect()
}
