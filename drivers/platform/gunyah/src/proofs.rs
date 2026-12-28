//! Bounds of what the hypervisor and the resource manager return.
use crate::{Buffers, Hypervisor, Receiver, Rm, Sender, Timeouts, hyp};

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
/// Two messages in any order never write outside of the buffers.
#[kani::proof]
#[kani::unwind(3)]
fn any_two_messages() {
    let (mut reply, mut event) = ([0; 232], [0; 232]);
    let buf = Buffers {
        request: &mut [],
        reply: &mut reply,
        event: &mut event,
    };
    let (tx, rx) = (Sender::new(Any, 0), Receiver::new(Any, 0));
    let mut rm = Rm::new(tx, rx, buf, Timeouts::DEFAULT, |_| ()).unwrap();
    rm.expect_reply(kani::any(), kani::any());
    for _ in 0..2 {
        let _ = rm.poll();
    }
    assert!(rm.reply_len().is_none_or(|n| n <= 232));
}
