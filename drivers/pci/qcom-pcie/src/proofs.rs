//! Contracts of the board programs, the hash and the table.
use crate::{
    LinkSpeed, Performance, PhySequence, Sequencer, StreamEntry,
    wire::{MANAGER_SIZE, PHY_SIZE, StreamTable, hash},
};

#[kani::proof]
#[kani::unwind(5)]
fn accepted_phy_writes_stay_in_the_window() {
    let words: [u32; 6] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 6);
    if let Ok(s) = PhySequence::new(&words[..len]) {
        assert!(len == 3 || len == 6);
        for w in s.iter() {
            assert!(u32::from(w.offset) < PHY_SIZE && w.offset & 3 == 0);
        }
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn accepted_manager_words_stay_below_the_start_register() {
    let words = [0; 4];
    let program: usize = kani::any();
    let branch: usize = kani::any();
    kani::assume(program <= 4 && branch <= 4);
    let s = Sequencer::new(
        &words[..program],
        &words[..branch],
        kani::any(),
        kani::any(),
    );
    if let Ok(s) = s {
        assert!(s.start() + 4 <= MANAGER_SIZE && s.start() & 3 == 0);
        for (at, _) in s.words() {
            assert!(at & 3 == 0 && at < s.start());
        }
    }
}

#[kani::proof]
#[kani::unwind(17)]
fn hash_keeps_functions_of_one_device_apart() {
    let id: u16 = kani::any();
    let other: u16 = kani::any();
    kani::assume(id ^ other < 256 && id != other);
    assert!(hash(id) != hash(other));
}

/// For any two slots, so for any hash.
#[kani::proof]
#[kani::unwind(4)]
fn both_requesters_resolve() {
    let (a, b): (u16, u16) = kani::any();
    let (first, second): (u8, u8) = kani::any();
    let mut t = StreamTable::empty();
    let one = StreamEntry {
        requester: a,
        sid: 1,
    };
    let two = StreamEntry {
        requester: b,
        sid: 2,
    };
    // One requester has one hash.
    kani::assume(a != b || first == second);
    assert!(t.insert(first, one).is_ok());
    if t.insert(second, two).is_ok() {
        assert!(a != b);
        assert!(t.follow(first, a) == Some(1) && t.follow(second, b) == Some(2));
    } else {
        assert!(a == b || (first == 255 && second == 255));
    }
}

#[kani::proof]
fn levels_are_ordered_votes_of_three_bits() {
    let Some(speed) = LinkSpeed::from_code(kani::any()) else {
        return;
    };
    kani::assume(speed <= LinkSpeed::Gt16);
    let [off, _] = Performance::Off.levels();
    let [idle, active] = Performance::Handover(speed).levels();
    let link = Performance::Link(speed).levels();
    assert!(off < idle && idle < active && active < 8);
    assert!(link == [active, active]);
}
