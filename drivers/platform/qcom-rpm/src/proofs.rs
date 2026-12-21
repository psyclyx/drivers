use crate::{Ack, Version, wire};
use rpm::{Resource, Set, Vote};
#[kani::proof]
fn sequence() {
    let id: u32 = kani::any();
    let next = wire::next(id);
    assert!(next >= 2);
    assert_ne!(next, id);
}
#[kani::proof]
#[kani::unwind(3)]
fn packed() {
    let r = Resource {
        kind: kani::any(),
        id: kani::any(),
    };
    kani::assume(r.id < 4096);
    let set = if kani::any() { Set::Active } else { Set::Sleep };
    let mut bytes = [0; 28];
    let v = Vote::word(kani::any(), kani::any());
    assert_eq!(
        wire::encode(Version::V1, 2, set, r, &[v], &mut bytes),
        Ok(28)
    );
    assert_eq!(bytes[0], 24);
    assert_eq!(bytes[3], 1);
    assert_eq!(bytes[12], 12);
    assert_eq!(bytes[14], r.id as u8);
    assert_eq!(bytes[15], (set as u8) << 4 | (r.id >> 8) as u8);
}
#[kani::proof]
#[kani::unwind(3)]
fn ack() {
    let mut data = [4, 0, 3, 1, 0, 0, 0, 0];
    let id: u32 = kani::any();
    data[4..].copy_from_slice(&id.to_le_bytes());
    if id < 2 {
        assert!(Ack::decode(Version::V1, &data).is_err());
    } else {
        assert_eq!(
            Ack::decode(Version::V1, &data),
            Ok(Ack {
                id,
                rejection: None
            })
        );
    }
}
