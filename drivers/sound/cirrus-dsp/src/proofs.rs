//! HALO image and transport bounds.
use crate::{Algorithm, Error, Layout, Register, Space, transport};
#[kani::proof]
fn spaces() {
    let k: u16 = kani::any();
    match Space::parse(k) {
        Ok(s) => assert_eq!(s as u16, k),
        Err(e) => assert_eq!(e, Error::Region(k)),
    }
}
#[kani::proof]
fn transfer() {
    let start: usize = kani::any();
    let len: usize = kani::any();
    let max: usize = kani::any();
    if let Ok(n) = transport::burst(Register::new(start), len, max) {
        assert!(n != 0 && n <= max && n & 3 == 0);
        assert!(len != 0 && len & 3 == 0 && start & 3 == 0);
        assert!(start + len <= 0x8000_0000);
    }
}
#[kani::proof]
fn window() {
    let chip = if kani::any() {
        Layout::Cs35l41
    } else {
        Layout::Cs40l26
    };
    let Ok(space) = Space::parse(kani::any()) else {
        return;
    };
    let word: u32 = kani::any();
    let byte: u32 = kani::any();
    let len: usize = kani::any();
    if let Ok(reg) = chip.register(space, word, byte, len) {
        let (base, limit, _) = chip.window(space);
        assert!(len > 0 && reg.offset & 3 == 0 && len & 3 == 0);
        assert!(reg.offset >= base as usize);
        assert!(reg.offset + len <= (base + limit) as usize);
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn algorithm() {
    let raw: [u8; 24] = kani::any();
    let a = Algorithm::decode(&raw);
    assert_eq!(a.id.to_be_bytes(), [raw[0], raw[1], raw[2], raw[3]]);
    assert_eq!(
        a.y_words.to_be_bytes(),
        [raw[20], raw[21], raw[22], raw[23]]
    );
}

#[kani::proof]
fn event_and_plain_controls_are_disjoint() {
    let c = crate::Control {
        id: 0,
        offset: 0,
        space: crate::Space::X,
        name: b"",
        kind: kani::any(),
        flags: kani::any(),
        len: kani::any(),
    };
    assert_eq!(c.stable(), c.readable(c.len as usize) && c.flags & 4 == 0);
    if c.acknowledged() || c.host_event() {
        assert!(!c.stable());
        assert_ne!(c.acknowledged(), c.host_event());
        assert!(c.readable(4));
        assert!(!c.writable(4));
        assert!(c.flags & 7 == 7);
    }
    if c.writable(4) {
        assert_eq!(c.len, 4);
        assert!(c.kind < 0x1000);
    }
}

#[kani::proof]
fn compare_words() {
    let a: [u8; 4] = kani::any();
    let b: [u8; 4] = kani::any();
    let x = a[1] == b[1] && a[2] == b[2] && a[3] == b[3];
    let full = x && a[0] == b[0];
    assert_eq!(Space::X.matches(a, b), x);
    assert_eq!(Space::Y.matches(a, b), x);
    assert_eq!(Space::Program.matches(a, b), full);
    assert_eq!(Space::PackedX.matches(a, b), full);
    assert_eq!(Space::PackedY.matches(a, b), full);
}
