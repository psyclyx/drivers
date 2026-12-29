//! Kani proofs of the pure parts. Run with `scripts/kani.sh -p mali-csf`.

use crate::fw::layout::{Blocks, CS, CSG, GLB, Layout, locate, separate};
use crate::heap::oom::{Answer, Limits, Passes, answer, chunk_pointer};
use crate::iface;
use crate::mmu::encode::{Attributes, MemoryType, lock_region, transcfg};
use crate::request::{Level, Toggle};
use crate::sched::plan::{Candidate, Class, MAX_PRIORITY, priorities};
use crate::sched::{Condition, SyncWait};
use crate::slots::{Acquire, Slot, Slots};
use crate::wire::image;
use crate::wire::instr::{Job, NOP, PER_LINE, mov32, mov48};

/// A lock region covers the range, is aligned to its size, and no smaller
/// one would do.
#[kani::proof]
fn lock_region_covers_and_is_smallest() {
    let (va, len): (u64, u64) = (kani::any(), kani::any());
    let Some(region) = lock_region(va, len) else {
        // Refused only for a reason.
        let last = va.checked_add(len.wrapping_sub(1));
        assert!(len == 0 || last.is_none_or(|l| (va ^ l) >> 48 != 0));
        return;
    };
    let log2 = (region & 0x3f) as u32 + 1;
    assert!((15..=48).contains(&log2));
    let base = region & !0x3f;
    assert_eq!(base & ((1 << log2) - 1), 0);
    let last = va + (len - 1);
    assert!(base <= va && last <= base + ((1 << log2) - 1));
    if log2 > 15 {
        assert_ne!(va >> (log2 - 1), last >> (log2 - 1));
    }
}

/// Leaf attributes touch neither the address nor the type bits, and the
/// memory type is the index into `MEMATTR`.
#[kani::proof]
fn attributes_stay_in_their_bits() {
    let a = Attributes {
        memory: if kani::any() {
            MemoryType::Cached
        } else {
            MemoryType::Uncached
        },
        write: kani::any(),
        execute: kani::any(),
        pbha: kani::any(),
    };
    match a.encode() {
        None => assert!(a.pbha > 15),
        Some(bits) => {
            assert_eq!(bits & (0x0000_ffff_ffff_f000 | 0b11), 0);
            assert_eq!(bits >> 2 & 7, a.memory as u64);
            assert_eq!(bits >> 8 & 3 == 3, a.memory == MemoryType::Cached);
            assert_eq!(bits >> 59 & 15, u64::from(a.pbha));
            assert_eq!(bits >> 54 & 1, u64::from(!a.execute));
            assert_eq!(bits >> 63, 0);
        }
    }
}

#[kani::proof]
fn transcfg_fields() {
    let va: u8 = kani::any();
    if let Some(t) = transcfg(va) {
        assert_eq!(t & 0xf, 6);
        assert_eq!(t >> 6 & 0x1f, 55 - u64::from(va));
    } else {
        assert!(!(25..=48).contains(&va));
    }
}

/// Asking is seen, asked twice is asked once, and an event raised after the
/// look survives the acknowledgement.
#[kani::proof]
fn toggles() {
    let (req, ack, later, mask): (u32, u32, u32, u32) =
        (kani::any(), kani::any(), kani::any(), kani::any());
    let t = Toggle(mask);
    let asked = t.ask(req, ack);
    assert_eq!(t.pending(asked, ack), mask);
    assert_eq!(asked & !mask, req & !mask);
    assert_eq!(t.ask(asked, ack), asked);
    let seen = t.acknowledge(req, ack);
    assert_eq!(seen & !mask, req & !mask);
    assert_eq!(t.pending(seen, ack), 0);
    assert_eq!(t.pending(seen, later), (ack ^ later) & mask);
}

#[kani::proof]
fn levels() {
    let (word, value, ack): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    let shift: u8 = kani::any();
    kani::assume(shift <= 28 && value < 8);
    let l = Level {
        mask: 7 << shift,
        shift,
    };
    let w = l.set(word, value);
    assert_eq!(l.get(w), value);
    assert_eq!(w & !l.mask(), word & !l.mask());
    assert_eq!((w ^ ack) & l.mask() == 0, l.get(ack) == value);
}

/// A chunk is only handed out within the limits, and only for counters that
/// make sense.
#[kani::proof]
fn out_of_memory() {
    let p = Passes {
        started: kani::any(),
        tiled: kani::any(),
        finished: kani::any(),
    };
    let limits = Limits {
        chunks: kani::any(),
        in_flight: kani::any(),
    };
    let (held, spare): (u32, bool) = (kani::any(), kani::any());
    let sane = p.finished <= p.tiled && p.tiled < p.started;
    match answer(p, limits, held, spare) {
        Answer::Broken => assert!(!sane),
        Answer::Grow => {
            assert!(sane && spare && held < limits.chunks);
            assert!(p.started - p.finished <= limits.in_flight);
        }
        Answer::Wait => assert!(sane),
    }
}

/// The address and the size of a chunk do not run into each other.
#[kani::proof]
fn chunk_pointers() {
    let (page, pages): (u64, u32) = (kani::any(), kani::any());
    kani::assume(page < 1 << 36 && pages <= 2048);
    let p = chunk_pointer(page << 12, pages << 12);
    assert_eq!(p >> 12, page);
    assert_eq!(p & 0xfff, u64::from(pages));
}

/// Immediates keep to their field.
#[kani::proof]
fn moves() {
    let (reg, value): (u8, u64) = (kani::any(), kani::any());
    let i = mov48(reg, value);
    assert_eq!((i >> 56, i >> 48 & 0xff), (1, u64::from(reg)));
    assert_eq!(i & 0xffff_ffff_ffff, value & 0xffff_ffff_ffff);
    let i = mov32(reg, value as u32);
    assert_eq!((i >> 56, i >> 48 & 0xff), (2, u64::from(reg)));
    assert_eq!(i & 0xffff_ffff_ffff, value & 0xffff_ffff);
}

/// The job sequence names only registers the stream was told are not its
/// own, waits for every scoreboard entry there is, and fills whole lines.
#[kani::proof]
fn job_sequence() {
    let job = Job {
        stream: kani::any(),
        len: kani::any(),
        flush_id: kani::any(),
        sync: kani::any(),
    };
    let (registers, scoreboards): (u8, u8) = (kani::any(), kani::any());
    kani::assume(registers >= 4 && (1..=16).contains(&scoreboards));
    let w = job.encode(registers, scoreboards);
    assert_eq!(w.len() as u32 % PER_LINE, 0);
    let addr = u64::from(registers) - 4;
    assert_eq!(w[5] >> 40 & 0xff, addr);
    assert_eq!(w[5] >> 32 & 0xff, addr + 2);
    assert_eq!(w[8] >> 16 & 0xffff, (1 << scoreboards) - 1);
    assert_eq!(w[9] >> 40 & 0xff, addr);
    assert_eq!(w[15], NOP);
}

/// Any entry anywhere in any file: no panic, no read past the end, the walk
/// moves on, and what is accepted keeps the promises the loader relies on.
/// [`image::Image::parse`] and the iterator only repeat this step.
#[kani::proof]
#[kani::unwind(6)]
fn image_entry() {
    const LEN: usize = 28;
    let bytes: [u8; LEN] = kani::any();
    let (at, end): (usize, usize) = (kani::any(), kani::any());
    kani::assume(end <= LEN && at < end);
    let Ok((section, next)) = image::entry(&bytes, end, at) else {
        return;
    };
    assert!(next > at && next <= end);
    if let Some(s) = section {
        assert!(s.va % 0x1000 == 0 && s.len % 0x1000 == 0 && s.len > 0);
        assert!(s.va.checked_add(s.len).is_some());
        assert!(s.data.len() <= s.len as usize);
    }
}

/// Whatever the firmware writes, only the section is read, and every block
/// the driver will touch lies in it and is aligned.
#[kani::proof]
#[kani::unwind(2)]
fn interface_discovery() {
    let size: u32 = kani::any();
    kani::assume(size <= 1 << 28);
    let read = |at: u32| -> u32 {
        assert!(at % 4 == 0 && at < size && size - at >= 4);
        kani::any()
    };
    if let Ok(l) = locate::<1, 1>(size, read) {
        let inside = |b: Blocks, (input, output): (u32, u32)| {
            assert!(b.input % 8 == 0 && b.input < size && size - b.input >= input);
            assert!(b.output % 8 == 0 && b.output < size && size - b.output >= output);
        };
        inside(l.glb, GLB);
        inside(l.csg[0], CSG);
        inside(l.cs[0][0], CS);
        assert!(l.suspend_size != 0);
    }
}

/// Wherever the blocks lie, an accepted layout has no line that both the
/// host and the firmware write.
#[kani::proof]
#[kani::unwind(5)]
fn interface_lines() {
    let block = || {
        let b = Blocks {
            input: kani::any(),
            output: kani::any(),
        };
        kani::assume(b.input < 1 << 28 && b.output < 1 << 28);
        b
    };
    let l = Layout::<1, 1> {
        version: iface::GlbVersion(1),
        groups: 1,
        queues: 1,
        features: iface::StreamFeatures(0),
        suspend_size: 1,
        glb: block(),
        csg: [block()],
        cs: [[block()]],
    };
    if separate(&l).is_ok() {
        for h in [l.glb.input, l.csg[0].input, l.cs[0][0].input] {
            for f in [l.glb.output, l.csg[0].output, l.cs[0][0].output] {
                assert!(h / 128 != f / 128);
            }
        }
    }
}

/// Any steps on two slots, however many: an owner is in one slot at most, a
/// pinned slot is never offered, and a cleared slot does nothing.
///
/// By induction: new slots are in a valid state, and a step from any valid
/// state does all this and leads to a valid state.
#[kani::proof]
#[kani::unwind(3)]
fn slots() {
    assert!(Slots::<2>::new(0b11).valid(None));
    // The caller pins one slot at most, and knows which.
    let mut s = Slots::<2>::any();
    let mut pinned = None;
    let owner: u64 = kani::any();
    if let Some(slot) = s.lookup(owner)
        && s.pins(slot) == 1
    {
        pinned = Some((slot, owner));
    }
    kani::assume(s.valid(pinned.map(|(slot, _)| slot)));

    let owner: u64 = kani::any();
    match s.acquire(owner) {
        Acquire::Hit(slot) => {
            assert_eq!(s.owner(slot.index()), Some((owner, slot)));
            if pinned.is_none() && kani::any() {
                assert!(s.pin(slot));
                pinned = Some((slot, owner));
            }
        }
        Acquire::Vacant(slot) => {
            assert!(pinned.is_none_or(|(p, _)| p.index() != slot.index()));
            if kani::any() {
                assert!(s.programmed(slot));
            }
        }
        Acquire::Evict(slot) => {
            assert!(pinned.is_none_or(|(p, _)| p != slot));
            assert_eq!(s.pins(slot), 0);
            if kani::any() {
                assert!(s.vacated(slot));
                assert!(!s.pin(slot) && !s.vacated(slot) && !s.programmed(slot));
            }
        }
        Acquire::Busy => assert!(false, "one of two slots is never pinned"),
    }
    if let Some((slot, owner)) = pinned {
        assert_eq!(s.lookup(owner), Some(slot));
    }
    let owner: u64 = kani::any();
    if let Some(slot) = s.lookup(owner) {
        assert_eq!(s.held_by(owner), Some(slot));
    }
    assert!(s.valid(pinned.map(|(slot, _)| slot)));
}

/// Every step of any caller, from any state that such steps lead to, with any
/// number of pins. What a step may do depends on the slot alone, a stale or
/// wrong name does nothing, and the other slot is as before. By induction:
///
/// * an owner is in one slot at most, whatever the state of the slot;
/// * a pinned slot is neither offered nor cleared, only a reset clears it;
/// * an owner whose slot is being cleared is offered that slot or none.
#[kani::proof]
#[kani::unwind(3)]
fn slots_any_step() {
    use crate::slots::State::{Claimed, Live, Retiring, Vacant};
    let new = Slots::<2>::new(0b11);
    assert!(new.sound());

    let mut s = Slots::<2>::any();
    kani::assume(s.sound());
    let old = s.clone();
    let (slot, owner) = (Slot::any(), kani::any());
    let was = old.seen(slot);
    // More pins than there can be groups.
    kani::assume(was.is_none_or(|(.., pins)| pins < u32::MAX));

    let mut touched = Some(slot.index());
    let step: u8 = kani::any();
    match step {
        0 => {
            let mine = old.held_by(owner);
            let retiring = mine.filter(|x| matches!(old.seen(*x), Some((Retiring, ..))));
            touched = match s.acquire(owner) {
                Acquire::Hit(x) => {
                    assert!(matches!(old.seen(x), Some((Live, o, _)) if o == owner));
                    None
                }
                Acquire::Vacant(x) => {
                    let before = old.seen(x);
                    assert!(
                        matches!(before, Some((Vacant, ..))) || before == Some((Claimed, owner, 0))
                    );
                    assert_eq!(s.seen(x), Some((Claimed, owner, 0)));
                    Some(x.index())
                }
                Acquire::Evict(x) => {
                    let Some((state, whose, 0)) = old.seen(x) else {
                        panic!("a pinned slot was offered")
                    };
                    assert!(state != Vacant && (mine.is_none() || retiring == Some(x)));
                    assert_eq!(s.seen(x), Some((Retiring, whose, 0)));
                    Some(x.index())
                }
                Acquire::Busy => {
                    let pinned = |x| old.pins(x) > 0;
                    assert!(match mine {
                        Some(x) => retiring == mine && pinned(x),
                        None => old.all_pinned(),
                    });
                    None
                }
            };
        }
        1 => {
            let ok = matches!(was, Some((Claimed, ..)));
            assert_eq!(s.programmed(slot), ok);
            let now = was.map(|(state, o, n)| (if ok { Live } else { state }, o, n));
            assert_eq!(s.seen(slot), now);
        }
        2 => {
            let ok = matches!(was, Some((Live, ..)));
            assert_eq!(s.pin(slot), ok);
            let now = was.map(|(state, o, n)| (state, o, n + u32::from(ok)));
            assert_eq!(s.seen(slot), now);
        }
        3 => {
            let ok = matches!(was, Some((.., n)) if n > 0);
            assert_eq!(s.unpin(slot), ok);
            let now = was.map(|(state, o, n)| (state, o, n - u32::from(ok)));
            assert_eq!(s.seen(slot), now);
        }
        4 => {
            let ok = was.is_some_and(|(state, ..)| state != Vacant);
            assert_eq!(s.retire(slot), ok);
            let now = was.map(|(state, o, n)| (if ok { Retiring } else { state }, o, n));
            assert_eq!(s.seen(slot), now);
        }
        5 => {
            let ok = matches!(was, Some((Retiring, _, 0)));
            assert_eq!(s.vacated(slot), ok);
            assert_eq!(s.seen(slot), if ok { None } else { was });
        }
        _ => {
            s.reset();
            assert!(was.is_none() || s.seen(slot).is_none());
            assert!(s.held_by(owner).is_none());
            touched = None;
        }
    }
    if step <= 5 {
        for i in 0..2 {
            assert!(touched == Some(i) || s.same(&old, i));
        }
    }
    assert!(s.sound());

    // Whoever is in a slot is found there, and nowhere else.
    if let Some((state, owner, _)) = s.seen(slot)
        && state != Vacant
    {
        assert_eq!(s.held_by(owner), Some(slot));
        assert_eq!(s.lookup(owner).is_some(), state == Live);
    }
}

/// The name of a cleared slot stays refused after the slot is in use again.
#[kani::proof]
#[kani::unwind(3)]
fn stale_slots() {
    let mut s = Slots::<2>::any();
    kani::assume(s.valid(None));
    let Acquire::Evict(old) = s.acquire(kani::any()) else {
        return;
    };
    assert!(s.vacated(old));
    if let Acquire::Vacant(new) = s.acquire(kani::any())
        && new.index() == old.index()
    {
        assert_ne!(new, old);
        assert!(!s.programmed(old) && s.programmed(new));
        assert!(!s.pin(old) && s.pin(new));
        assert!(!s.unpin(old) && !s.retire(old) && !s.vacated(old));
        assert_eq!((s.pins(old), s.pins(new)), (0, 1));
    }
}

/// Every wait ends at the value it names or beyond, and a 32-bit wait does
/// not look at the other half.
#[kani::proof]
fn sync_waits() {
    let wide: bool = kani::any();
    let value: u64 = kani::any();
    kani::assume(wide || value >> 32 == 0);
    let wait = |condition| SyncWait {
        va: 0,
        value,
        condition,
        wide,
    };
    let seen: u64 = kani::any();
    let other: u32 = kani::any();
    let v = if wide { seen } else { seen & 0xffff_ffff };
    assert_eq!(wait(Condition::AtMost).over(seen), v <= value);
    assert_eq!(wait(Condition::Above).over(seen), v > value);
    assert_eq!(wait(Condition::AtLeast).over(seen), v >= value);
    if !wide {
        let noise = seen ^ u64::from(other) << 32;
        assert_eq!(
            wait(Condition::Above).over(seen),
            wait(Condition::Above).over(noise)
        );
    }
}

/// Priorities fall with rank, and none is one that another group still
/// holds: slots change one at a time, and two groups must never share one.
#[kani::proof]
#[kani::unwind(6)]
fn priorities_never_meet() {
    let on = |slot: u8| {
        let p: u8 = kani::any();
        kani::assume(p <= MAX_PRIORITY);
        kani::any::<bool>().then_some((slot, p))
    };
    let groups: [Candidate; 4] = core::array::from_fn(|i| Candidate {
        class: Class::Medium,
        space: 0,
        on: on(i as u8),
        idle: false,
        usable: true,
        turn: 0,
    });
    for i in 0..4 {
        for k in 0..i {
            if let (Some(a), Some(b)) = (groups[i].on, groups[k].on) {
                kani::assume(a.1 != b.1);
            }
        }
    }
    // Any three of the four, in any order.
    let order: [usize; 3] = kani::any();
    kani::assume(order.iter().all(|&i| i < 4));
    kani::assume(order[0] != order[1] && order[0] != order[2] && order[1] != order[2]);
    let given = priorities::<3>(&groups, &order.map(Some));
    assert!(given[0] <= MAX_PRIORITY && given[0] > given[1] && given[1] > given[2]);
    for rank in 0..3 {
        for (i, g) in groups.iter().enumerate() {
            assert!(i == order[rank] || g.on.is_none_or(|(_, p)| p != given[rank]));
        }
    }
}
