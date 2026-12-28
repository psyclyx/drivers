//! Ring arithmetic, packet framing and message decoding.
use crate::{
    Class, Core, Region,
    queue::{Queue, advance, used},
    wire::{COMMAND_WORDS, MESSAGE_WORDS, Message, Op, Packet},
};

fn core() -> Core {
    if kani::any() { Core::Ipe } else { Core::Ofe }
}
/// A write of `n` words that leaves one word free adds exactly `n`, and no
/// index leaves the ring.
#[kani::proof]
fn rings_count_exactly() {
    let size = if kani::any() {
        Queue::Message.words()
    } else {
        Queue::Log.words()
    };
    let (read, write, n): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(read < size && write < size);
    let before = used(read, write, size);
    assert!(before < size);
    kani::assume(n < size - before);
    let next = advance(write, n, size);
    assert!(next < size);
    assert_eq!(used(read, next, size), before + n);
}
/// Session packets state their size and address the session's domain.
#[kani::proof]
fn packets_are_framed() {
    let (token, handle, addr) = (kani::any(), kani::any(), kani::any());
    let c = core();
    let p = match kani::any::<u8>() % 5 {
        0 => Packet::open(c, Class::SemiRealTime, token),
        1 => Packet::buffer(c, Op::Frame, [token, 1], handle, addr),
        2 => Packet::abort(c, token, handle),
        3 => Packet::close(c, token, handle),
        _ => Packet::map(c, true, token, handle, &[Region::new(addr, 1)]).unwrap(),
    };
    let words = p.words();
    assert!(words.len() <= COMMAND_WORDS);
    assert_eq!(words[0] as usize, 4 * words.len());
    let domain = match c {
        Core::Ipe => 1,
        Core::Ofe => 4,
    };
    assert_eq!(words[1] >> 24, domain);
}
/// No message of the firmware makes the decoder panic.
#[kani::proof]
fn every_message_decodes() {
    let words: [u32; MESSAGE_WORDS] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= MESSAGE_WORDS);
    let m = Message::parse(core(), &words[..len]);
    if len >= 10 {
        assert!(m.is_some());
    }
}
