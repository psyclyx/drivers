//! Mailbox geometry and the log request.
use crate::wire::{DESC, Mailbox, log_request};

fn any() -> Mailbox {
    Mailbox {
        offset: kani::any(),
        size: kani::any(),
    }
}
#[kani::proof]
fn a_mailbox_that_fits_stays_inside() {
    let (b, len) = (any(), kani::any::<usize>());
    if b.fits(len) {
        assert!(b.offset as usize >= DESC);
        // Any message with its length word ends within the memory.
        let n: u32 = kani::any();
        kani::assume(n <= b.room());
        assert!(b.offset as usize + 4 + n as usize <= len);
    }
}
#[kani::proof]
fn mailboxes_apart_share_no_byte() {
    let (a, b) = (any(), any());
    let len: usize = kani::any();
    if a.fits(len) && b.fits(len) && a.apart(b) {
        let at: u64 = kani::any();
        let holds = |m: Mailbox| at >= m.offset.into() && at - u64::from(m.offset) < m.size.into();
        assert!(!(holds(a) && holds(b)));
    }
    assert_eq!(a.apart(b), b.apart(a));
}
#[kani::proof]
fn log_request_layout() {
    let (buffer, capacity) = (kani::any(), kani::any());
    let r = log_request(buffer, capacity);
    assert_eq!(r[..4], [0xd9, 0x01, 0x18, 0x48]);
    assert_eq!(u32::from_le_bytes([r[4], r[5], r[6], r[7]]), capacity);
    assert_eq!(u32::from_le_bytes([r[8], r[9], r[10], r[11]]), buffer);
}
