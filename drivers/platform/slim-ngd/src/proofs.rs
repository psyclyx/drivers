//! Bounded wire and register invariants.
use crate::{
    Frame, Pipes, regs,
    wire::{self, Expected},
};

#[kani::proof]
fn windows_and_pipes() {
    let rev: u16 = kani::any();
    let id: u8 = kani::any();
    let base = regs::base(rev, id);
    assert!(base + 0x104 <= 0x3000);
    assert!(base.abs_diff(regs::base(rev, id ^ 1)) >= 0x200);
    let rx: u8 = kani::any();
    if let Ok(pair) = Pipes::new(rx) {
        assert_eq!(pair.tx, pair.rx + 1);
    } else {
        assert_eq!(rx, 255);
    }
}

#[kani::proof]
#[kani::unwind(33)]
fn bounded_receive() {
    let bytes: [u8; 32] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 32);
    if let Ok(frame) = Frame::parse(&bytes[..n]) {
        assert!(frame.bytes() >= 2 && frame.bytes() <= n);
        assert!(frame.padded().len() <= 32);
        assert_eq!(
            frame.payload().len() + 2 + usize::from(frame.destination().is_some()),
            frame.bytes()
        );
        assert_eq!(frame.kind(), bytes[0] >> 5);
        assert_eq!(frame.code(), bytes[1] & 127);
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn ack_requires_matching_transaction() {
    let tid = kani::any();
    let incoming = kani::any();
    let status: u8 = kani::any();
    let frame = Frame::new(6, wire::ACK, Some(1), &[incoming, status]).unwrap();
    let reply = Expected::Ack(tid);
    assert_eq!(reply.matches(&frame), tid == incoming);
    assert_eq!(
        reply.check(&frame).is_ok(),
        tid == incoming && status & 0x20 != 0
    );
}

#[kani::proof]
#[kani::unwind(10)]
fn sps_word_cursor() {
    let word: [u8; 4] = kani::any();
    let mut assembly = crate::queue::Assembly::default();
    let mut out = assembly.push(word);
    let mut count = 1;
    while matches!(out, Ok(None)) {
        out = assembly.push([0; 4]);
        count += 1;
        assert!(count <= 8);
    }
    if let Ok(Some(frame)) = out {
        assert_eq!(frame.padded().len(), count * 4);
    }
}
