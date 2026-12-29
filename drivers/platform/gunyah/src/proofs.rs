//! Bounds of what the hypervisor and the resource manager return.
use crate::{Buffers, Hypervisor, Receiver, Rm, Sender, Timeouts, hyp};
use gunyah_rm::{event::Event, rpc::PART};

// Any answer to any call.
struct Any;
impl Hypervisor for Any {
    fn call(&self, _: u16, _: [u64; 4]) -> [u64; 4] {
        kani::any()
    }
    fn send(&self, _: u16, _: u64, _: &[u8], _: u64) -> [u64; 2] {
        kani::any()
    }
    fn receive(&self, _: u16, _: u64, data: &mut [u8]) -> [u64; 3] {
        // The first bytes matter, the rest stays zero.
        let head: [u8; 12] = kani::any();
        data[..12].copy_from_slice(&head);
        kani::any()
    }
}
/// Success needs a zero in the low half, and only that.
#[kani::proof]
fn only_zero_is_success() {
    let x0: u64 = kani::any();
    assert!(hyp::check(x0).is_ok() == (x0 as u32 == 0));
}
/// The length of a received message stays in its buffer.
#[kani::proof]
fn received_length() {
    let mut b = [0; 240];
    if let Ok(Some(n)) = Receiver::new(Any, 0).receive(&mut b) {
        assert!(n <= 240);
    }
}
/// Any messages in any order never write outside of the buffers. A new
/// client is in a valid state, and one message in any valid state leads to a
/// valid state again. So this covers two messages and any other number.
/// Events are decoded in the proof below, for any content of the buffer.
#[kani::proof]
#[kani::unwind(3)]
#[kani::stub(Event::parse, any_event)]
fn any_messages() {
    let (mut reply, mut event) = ([0; PART], [0; PART]);
    let buf = Buffers {
        request: &mut [],
        reply: &mut reply,
        event: &mut event,
    };
    let (tx, rx) = (Sender::new(Any, 0), Receiver::new(Any, 0));
    let mut rm = Rm::new(tx, rx, buf, Timeouts::DEFAULT, |_| ()).unwrap();
    assert!(rm.is_valid());
    rm.any_state();
    let _ = rm.poll();
    assert!(rm.is_valid());
}
/// Any event of any length that fits the buffer decodes or not, but never
/// reads outside of it. The one with lists in it is a proof of its own.
#[kani::proof]
#[kani::unwind(3)]
fn any_event_decodes_or_not() {
    decodes_or_not(|id| id != MEM_SHARED);
}
#[kani::proof]
#[kani::unwind(3)]
fn any_shared_memory_decodes_or_not() {
    decodes_or_not(|id| id == MEM_SHARED);
}
const MEM_SHARED: u32 = 0x5110_0011;
fn decodes_or_not(case: impl Fn(u32) -> bool) {
    let event: [u8; PART] = kani::any();
    let (id, len) = (kani::any(), kani::any());
    kani::assume(case(id) && len <= PART);
    let _ = Event::parse(id, &event[..len]);
}
// Any answer. (The bound gives it the signature of the method: a lifetime
// that belongs to the type.)
fn any_event<'a: 'a>(id: u32, b: &'a [u8]) -> Option<Event<'a>> {
    assert!(b.len() <= PART);
    kani::any::<bool>().then_some(Event::Unknown(id, b))
}
