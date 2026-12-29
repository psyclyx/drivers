//! Proofs.
use crate::ctrl::{handle, index};
use crate::layout::{Client, Config, ENTRY, Layout, Share};
use crate::queue::{WORDS, free, next, sane};
use crate::table::{CONTROLLER, COUNT, NATIVE, give};

/// A message written where there is room does not touch one that waits, does
/// not make the queue look empty, and stays inside.
#[kani::proof]
fn a_message_fits() {
    let (read, write, entries): (u32, u32, u32) = kani::any();
    kani::assume(entries > 1 && entries <= 0x1_0000);
    let size = entries * WORDS;
    kani::assume(sane(read, size) && sane(write, size));
    kani::assume(free(read, write, size) > WORDS);
    assert!(write + WORDS <= size);
    let after = next(write, size);
    assert!(sane(after, size) && after != read);
    assert_eq!(free(read, after, size), free(read, write, size) - WORDS);
}

/// Taking one frees exactly its space.
#[kani::proof]
fn a_message_is_taken_once() {
    let (read, write, entries): (u32, u32, u32) = kani::any();
    kani::assume(entries > 1 && entries <= 0x1_0000);
    let size = entries * WORDS;
    kani::assume(sane(read, size) && sane(write, size) && read != write);
    let after = next(read, size);
    assert!(sane(after, size));
    let left = free(after, write, size);
    assert_eq!(left, free(read, write, size) + WORDS);
}

/// A handle names one entry of this table and nothing else.
#[kani::proof]
fn handles_come_back() {
    let i: u32 = kani::any();
    kani::assume(i < 0x1_0000);
    assert_eq!(index(handle(i)), Some(i));
    let h: u32 = kani::any();
    assert!(index(h).is_none_or(|i| handle(i) == h));
}

/// Giving one reference back leaves the others.
#[kani::proof]
fn references_are_independent() {
    let have: u32 = kani::any();
    for kind in [CONTROLLER, NATIVE, COUNT] {
        match give(have, kind) {
            None => assert!(have & kind == 0),
            Some(left) => {
                assert!(left & !kind == have & !kind);
                assert!(left < have);
            }
        }
    }
}

fn config() -> Config {
    let mut cfg = Config::CANOE;
    let one = |most: u8, receives| {
        let (clients, entries): (u8, u16) = kani::any();
        kani::assume(clients <= most && entries > 1 && entries <= 0x320);
        Share {
            clients,
            receives,
            entries,
            watermark: kani::any(),
        }
    };
    cfg.fences = kani::any();
    kani::assume(cfg.fences >= 1 && cfg.fences <= 0x1_0000);
    cfg.shares = [
        one(1, true),
        one(8, true),
        one(8, true),
        one(1, true),
        one(1, true),
        one(1, false),
    ];
    cfg
}

/// Whatever the device tree says, a client's lock lies before the table,
/// the table before the clients' areas, and these before the end. One proof
/// for each kind of client. The camera's front end has none, as it neither
/// has a lock nor receives.
#[kani::proof]
#[kani::unwind(7)]
fn nothing_overlaps_the_gpu() {
    stays_apart(Client::Gpu);
}
#[kani::proof]
#[kani::unwind(7)]
fn nothing_overlaps_the_image_processor() {
    stays_apart(Client::Ipe);
}
#[kani::proof]
#[kani::unwind(7)]
fn nothing_overlaps_video() {
    stays_apart(Client::Vpu);
}
#[kani::proof]
#[kani::unwind(7)]
fn nothing_overlaps_a_display() {
    stays_apart(Client::Display(kani::any()));
}
#[kani::proof]
#[kani::unwind(7)]
fn nothing_overlaps_a_validation_client() {
    stays_apart(Client::Validation(kani::any()));
}
fn stays_apart(client: Client) {
    let cfg = config();
    let l = Layout::of(&cfg);
    let (Ok(number), Ok(area)) = (l.number(client), l.area(client)) else {
        return;
    };
    assert!(Layout::control().len <= l.lock(number));
    assert!(l.lock(number) + 64 <= l.entry(0));
    assert!(l.entry(cfg.fences - 1) + ENTRY <= area.at);
    for i in 0..area.queues {
        let q = area.queue(i);
        assert!(area.at < q.header && q.header + 192 <= area.queue(0).data);
        assert!(q.data + q.bytes <= area.at + area.len);
    }
    assert!(area.queue(0).data + area.queue(0).bytes <= area.queue(1).data);
    assert!(area.at + area.len <= l.end && l.end <= cfg.bytes());
    // And its neighbour's area starts where this one ends.
    if let Client::Display(i) = client
        && let Ok(after) = l.area(Client::Display(i.wrapping_add(1)))
        && i < u8::MAX
    {
        assert!(area.at + area.len == after.at);
    }
}
