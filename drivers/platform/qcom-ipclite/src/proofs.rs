//! Proofs.
use crate::fifo::{MESSAGE, filled, has_room, next, sane};
use crate::layout::{Hosts, PAIR_LEN, QUEUE_LEN, QUEUES};
use crate::{Host, lock_word};

fn index() -> u32 {
    let i: u32 = kani::any();
    kani::assume(sane(i));
    i
}

/// A message written where there is room does not touch one that waits, does
/// not make the queue look empty, and stays inside.
#[kani::proof]
fn a_message_fits() {
    let (head, tail) = (index(), index());
    kani::assume(has_room(head, tail));
    assert!(head + MESSAGE <= QUEUE_LEN);
    let after = next(head);
    assert!(sane(after) && after != tail);
    assert_eq!(filled(after, tail), filled(head, tail) + MESSAGE);
}

/// Taking a message keeps the indices sane and leaves one less.
#[kani::proof]
fn a_message_is_taken_once() {
    let (head, tail) = (index(), index());
    kani::assume(filled(head, tail) >= MESSAGE);
    assert!(tail + MESSAGE <= QUEUE_LEN);
    let after = next(tail);
    assert!(sane(after));
    assert_eq!(filled(head, after), filled(head, tail) - MESSAGE);
}

/// Every partition of the application processors lies before the locks, and
/// no two are the same.
#[kani::proof]
#[kani::unwind(10)]
fn partitions_do_not_overlap() {
    let mask: u32 = kani::any();
    kani::assume(mask < 512 && mask & 1 == 1);
    let hosts = Hosts(mask);
    let (a, b): (usize, usize) = kani::any();
    kani::assume(a < b && b < 9);
    let (a, b) = (Host::ALL[a], Host::ALL[b]);
    kani::assume(hosts.contains(a) && hosts.contains(b));
    assert!(hosts.of_apps(a) + PAIR_LEN <= hosts.of_apps(b));
    assert!(hosts.of_apps(b) + PAIR_LEN <= hosts.locks());
    assert!(QUEUES[1] + QUEUE_LEN as usize <= PAIR_LEN);
}

/// A lock word names its owner, and 0 nobody.
#[kani::proof]
fn lock_words_differ() {
    let (a, b): (usize, usize) = kani::any();
    kani::assume(a < 9 && b < 9);
    let (x, y) = (lock_word(Host::ALL[a]), lock_word(Host::ALL[b]));
    assert!(x != 0 && (x == y) == (a == b));
}
