use crate::wire;
#[kani::proof]
#[kani::unwind(28)]
fn framing() {
    let code: u8 = kani::any();
    let len: u16 = kani::any();
    let seq: bool = kani::any();
    let h = wire::header(code, len, seq);
    assert_eq!(wire::length(h), len as usize);
    assert!(wire::valid(h));
    assert_eq!(h[3] & 64 != 0, seq);
}
#[kani::proof]
#[kani::unwind(6)]
fn crossing() {
    let data: [u8; 3] = kani::any();
    let at: u8 = kani::any();
    kani::assume(at < 8);
    let n = wire::bits(&data, at as usize, 16).unwrap();
    assert_eq!(
        n,
        (u32::from_le_bytes([data[0], data[1], data[2], 0]) >> at) & 0xffff
    );
}

#[kani::proof]
fn v1_read_progress() {
    let len = usize::from(kani::any::<u16>());
    let tail = usize::from(kani::any::<u8>());
    let cap = usize::from(kani::any::<u16>());
    let offset = kani::any::<usize>();
    kani::assume((1..=5).contains(&tail));
    kani::assume((4..=2048).contains(&cap));
    kani::assume(offset < len + tail);
    let (p, t) = wire::continuation(cap, len, tail, offset);
    assert!(p.start <= p.end && p.end <= len);
    assert!(t.start <= t.end && t.end <= tail);
    assert_eq!(p.start + t.start, offset);
    let next = p.end + t.end;
    assert!(offset < next && next <= len + tail);
    assert!(next - offset + 2 <= cap);
    assert!(next == len + tail || next - offset + 2 == cap);
}
