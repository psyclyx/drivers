use crate::{Credits, Tag};
#[kani::proof]
fn wire() {
    let h: [u8; 3] = kani::any();
    if let Ok(t) = Tag::decode(h) {
        assert_eq!(t.header(h[0] & 16 != 0, h[2] as usize), Ok(h));
    }
}
#[kani::proof]
fn credit() {
    let n: u8 = kani::any();
    let mut c = Credits::new(n);
    let ok = c.take().is_ok();
    assert_eq!(ok, n != 0);
    assert_eq!(
        c.available(),
        if n == 255 {
            None
        } else {
            Some(n.saturating_sub(1))
        }
    );
}
#[kani::proof]
fn link() {
    use crate::connection::Connection;
    let [limit, credits, id]: [u8; 3] = kani::any();
    let c = Connection::created(&[limit, credits, id]);
    assert_eq!(c.is_ok(), limit > 0 && id > 0 && id < 16);
    if let Ok(c) = c {
        assert_eq!(c.limit(), limit);
        assert_eq!(c.id(), id);
        assert_eq!(c.available().is_some(), credits != 255);
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn replenish() {
    let initial: u8 = kani::any();
    let one: u8 = kani::any();
    let two: u8 = kani::any();
    let mut c = Credits::new(initial);
    let result = c.replenish(2, &[2, 2, one, 2, two]);
    let sum = u16::from(initial) + u16::from(one) + u16::from(two);
    if initial == 255 {
        assert!(result.is_ok() && c.available().is_none());
    } else if sum > 255 {
        assert!(result.is_err() && c.available() == Some(initial));
    } else {
        assert!(result.is_ok() && c.available() == Some(sum as u8));
    }
}
#[kani::proof]
fn first_fragment() {
    let data = [0; 16];
    let len: usize = kani::any();
    let limit: u8 = kani::any();
    kani::assume(len <= 16 && limit != 0);
    let mut f = crate::Fragments::new(Tag::Data(1), &data[..len], limit).unwrap();
    let first = f.next().unwrap();
    assert!(first.payload.len() <= usize::from(limit));
    assert_eq!(first.more, len > usize::from(limit));
    assert_eq!(first.more, f.next().is_some());
}
#[kani::proof]
fn route() {
    use crate::{
        params::Tlv,
        routing::{Entry, Key},
    };
    let bytes: [u8; 4] = kani::any();
    let tag: u8 = kani::any();
    if let Ok(e) = Entry::parse(Tlv { tag, value: &bytes }) {
        assert_eq!(tag & !0x40, 3);
        assert_eq!(e.target, bytes[0]);
        assert_eq!(e.power, bytes[1]);
        assert!(matches!(e.key,Key::System(code) if code==u16::from_be_bytes([bytes[2],bytes[3]])));
        assert_eq!(e.size(), Ok(6));
    }
}
