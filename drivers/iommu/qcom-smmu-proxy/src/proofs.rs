//! Message lengths and mappings.
use crate::{Access, Bank, Direction, Request, wire};
#[kani::proof]
#[kani::unwind(6)]
fn requests_state_their_length() {
    let a = Access {
        vm: kani::any(),
        rights: kani::any(),
    };
    let list = [a; 5];
    let count: usize = kani::any();
    kani::assume(count <= 5);
    let bank = Bank(kani::any());
    let handle = kani::any();
    let request = match kani::any::<u8>() {
        0 => Request::Map {
            handle,
            bank,
            access: &list[..count],
        },
        1 => Request::Unmap { handle },
        _ => Request::Switch {
            bank,
            direction: Direction::Release,
        },
    };
    let mut raw = [0; wire::REQUEST];
    if let Ok(n) = request.write(&mut raw) {
        assert!(n <= raw.len() && n % 4 == 0);
        assert_eq!(raw[4] as usize, n);
        assert_eq!(u32::from(raw[0]) + 1, request.response());
    } else {
        assert!(matches!(request, Request::Map { .. }) && (count == 0 || count > 4));
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn mappings_do_not_wrap() {
    let raw: [u8; 32] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= raw.len());
    if let Ok(r) = wire::Response::parse(&raw[..n]) {
        assert!(n >= 12);
        assert_eq!(r.mapping.is_some(), r.id == 1 && r.status == 0);
        if let Some(m) = r.mapping {
            assert!(m.len != 0 && m.address.checked_add(m.len).is_some());
        }
    }
}
