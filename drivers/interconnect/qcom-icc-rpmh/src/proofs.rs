use crate::vote::{Batch, scale};
use rpmh::{PAYLOAD, bcm::COMMIT};

/// Only a zero amount votes for nothing.
#[kani::proof]
fn scaling() {
    let v = u64::from(kani::any::<u16>());
    let by = u64::from(kani::any::<u8>());
    kani::assume(by != 0);
    let r = scale(v, by);
    assert_eq!(r == 0, v == 0);
    assert!(r <= v);
}
/// Requests cover all votes, fit the payload and end on a commit, and no
/// other vote commits early.
#[kani::proof]
#[kani::unwind(23)]
fn batches() {
    const N: usize = 18;
    // Up to three domains with free borders.
    let (a, b): (usize, usize) = (kani::any(), kani::any());
    kani::assume(a <= b && b <= N && a <= PAYLOAD && b - a <= PAYLOAD && N - b <= PAYLOAD);
    let vcd = |i: usize| u8::from(i >= a) + u8::from(i >= b);
    let batch = Batch::new((0..N).map(|i| (vcd(i), i as u32 + 1, 0)), true);
    let commands = batch.commands();
    assert_eq!(commands.len(), N);
    let mut end = 0;
    for &n in batch.sizes() {
        assert!(n != 0 && usize::from(n) <= PAYLOAD);
        end += usize::from(n);
        assert!(commands[end - 1].data == COMMIT);
    }
    assert_eq!(end, N);
    let i: usize = kani::any();
    kani::assume(i < N);
    let last = i + 1 == N || vcd(i) != vcd(i + 1);
    assert_eq!(commands[i].data == COMMIT, last);
    assert_eq!(commands[i].wait, last);
    assert_eq!(commands[i].addr, i as u32 + 1);
}
