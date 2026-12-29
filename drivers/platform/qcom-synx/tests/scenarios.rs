//! One fence at a time.
#![allow(missing_docs, clippy::unwrap_used, clippy::many_single_char_names)]
use qcom_synx::{
    Core, ENTRIES, Error, Fault, Handle, Invalid, Link, Table, message, parse, status,
};
use qcom_synx_model::{Firmware, LEN, Region, STRIDE};

struct World {
    region: Region,
    t: Table<Region>,
    camera: Firmware,
    video: Firmware,
}

fn ready(seed: u64) -> World {
    let region = Region::phone(seed);
    let mut t = Table::new(region.clone(), STRIDE).unwrap();
    t.start();
    World {
        camera: Firmware::new(&region, Core::Icp),
        video: Firmware::new(&region, Core::Iris),
        region,
        t,
    }
}

impl Drop for World {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            assert_eq!(self.region.wrong(), [] as [String; 0]);
        }
    }
}

const SEEDS: core::ops::Range<u64> = 1..40;
const OK: u32 = status::SUCCESS;

fn invalid<T>(e: Invalid) -> Result<T, Error> {
    Err(Error::Invalid(e))
}

#[test]
fn regions() {
    let new = |len, custom| Table::new(Region::new(len, 1), custom).map(|_| ());
    assert_eq!(new(LEN, STRIDE), Ok(()));
    assert_eq!(new(520 + ENTRIES * 0x30, 0x30), Ok(()));
    assert_eq!(
        new(520 + ENTRIES * 0x30 - 4, 0x30),
        invalid(Invalid::Region)
    );
    assert_eq!(new(520 + ENTRIES * 40, 0), Ok(()), "the default is 40");
    assert_eq!(new(520 + ENTRIES * 40 - 4, 0), invalid(Invalid::Region));
    for custom in [4, 36, 42, u32::MAX, u32::MAX - 3] {
        assert_eq!(new(1 << 20, custom), invalid(Invalid::Region), "{custom}");
    }
    assert_eq!(new(0, 0), invalid(Invalid::Region));
}

#[test]
fn a_start_clears_everything() {
    let w = ready(1);
    assert_eq!(w.region.remote(0), 1, "entry 0 is no fence");
    for at in (4..LEN).step_by(4) {
        assert_eq!(w.region.remote(at), 0, "{at:#x}");
    }
}

#[test]
fn a_new_fence_as_the_others_see_it() {
    for seed in SEEDS {
        let mut w = ready(seed);
        let h = w.t.create(0x1122_3344_5566_7788).unwrap();
        assert_eq!(h.number(), 0x10_0001);
        let e = w.region.entry(1);
        assert_eq!(e[..4], [1, 0x10_0001, 1, 1]);
        assert_eq!(e[4..], [0, 0, 0, 0, 0x5566_7788, 0x1122_3344, 0, 0]);
        assert_eq!(w.t.key(h), Ok(0x1122_3344_5566_7788));
        assert_eq!(w.t.status(h), Ok(None));
        w.t.release(h).unwrap();
        assert_eq!(w.region.entry(1), [0; 12]);
        assert_eq!(w.region.taken(), []);
        assert_eq!(w.t.release(h), invalid(Invalid::Handle));
        assert_eq!(w.t.status(h), invalid(Invalid::Handle));
    }
}

#[test]
fn numbers_that_are_no_fences() {
    let mut w = ready(1);
    let h = w.t.create(0).unwrap().number();
    let others = [
        0,
        1,
        0x10_0000,
        0x10_1000,
        0x20_0001,
        0x14_0001,
        h + 1,
        u32::MAX,
    ];
    for n in others {
        assert_eq!(w.t.import(n), invalid(Invalid::Handle), "{n:#x}");
    }
    assert_eq!(w.region.entry(1)[2], 1);
}

#[test]
fn the_camera_signals_and_the_video_unit_waits() {
    for seed in SEEDS {
        let mut w = ready(seed);
        let n = w.camera.create();
        let h = w.t.import(n).unwrap();
        w.video.import(n, true);
        assert!(w.video.wait(n));
        assert_eq!(w.t.wait(h), Ok(None));
        w.camera.signal(n, OK);
        assert_eq!(w.region.told(), [(Core::Apps, n, OK), (Core::Iris, n, OK)]);
        assert_eq!(w.t.wait(h), Ok(Some(OK)));
        w.camera.release(n);
        w.video.release(n);
        assert_eq!(w.t.status(h), Ok(Some(OK)), "still held here");
        w.t.release(h).unwrap();
        assert_eq!(w.region.taken(), []);
    }
}

#[test]
fn this_side_signals() {
    for seed in SEEDS {
        let mut w = ready(seed);
        let h = w.t.create(0).unwrap();
        w.video.import(h.number(), true);
        assert!(w.video.wait(h.number()));
        assert_eq!(w.t.wait(h), Ok(None));
        for bad in [0, 1, 7, 64] {
            assert_eq!(w.t.signal(h, bad), invalid(Invalid::Status(bad)));
        }
        w.t.signal(h, 65).unwrap();
        let n = h.number();
        assert_eq!(w.region.told(), [(Core::Apps, n, 65), (Core::Iris, n, 65)]);
        assert!(!w.video.wait(n));
        assert_eq!(w.t.signal(h, OK), invalid(Invalid::Signalled));
        assert_eq!(w.t.status(h), Ok(Some(65)));
        assert_eq!(w.region.told(), []);
        assert_eq!(w.region.entry(1)[3] >> 16, 0, "nobody waits");
    }
}

#[test]
fn messages() {
    let mut w = ready(1);
    let h = w.t.create(0).unwrap();
    assert_eq!(message(h, 2), 0x0010_0001_0000_0002);
    assert_eq!(parse(0x0010_0001_0000_0002), (h, 2));
}

#[test]
fn a_full_table() {
    let mut w = ready(1);
    let all: Vec<Handle> = (1..ENTRIES).map(|_| w.t.create(0).unwrap()).collect();
    assert_eq!(all.last().unwrap().number(), 0x10_0fff);
    assert_eq!(w.t.create(0), invalid(Invalid::TableFull));
    w.t.release(all[77]).unwrap();
    assert_eq!(w.t.create(0), Ok(all[77]));
}

/// The other side takes the bit this side was about to.
#[test]
fn two_look_for_an_entry() {
    let mut w = ready(1);
    let camera = w.camera.clone();
    w.region.meanwhile(move || {
        let _ = camera.create();
    });
    let h = w.t.create(0).unwrap();
    assert_eq!(h.number(), 0x10_0002);
    assert_eq!(w.region.taken(), [1, 2]);
}

#[test]
fn an_entry_that_is_not_clear() {
    for word in [0, 1, 2, 3, 4, 8, 9] {
        let mut w = ready(1);
        w.region.set_remote(520 + STRIDE as usize + word * 4, 1);
        let dirty = Error::Device(Fault::Dirty(1));
        assert_eq!(w.t.create(0), Err(dirty), "{word}");
        assert_eq!(w.t.create(0).unwrap().number(), 0x10_0002);
    }
}

// ---- joins -------------------------------------------------------------------

#[test]
fn a_join_ends_with_its_last_part() {
    for seed in SEEDS {
        let mut w = ready(seed);
        let (a, b) = (w.t.create(0).unwrap(), w.t.create(0).unwrap());
        let n = w.camera.create();
        let c = w.t.import(n).unwrap();
        let j = w.t.merge(&[a, b, c], 9).unwrap();
        assert_eq!(w.t.key(j), Ok(9));
        let e = w.region.entry(4);
        assert_eq!(e[..4], [1, j.number(), 3 << 16 | 2, 1]);
        assert_eq!(w.t.signal(j, OK), invalid(Invalid::Joined));
        assert_eq!(w.t.wait(j), Ok(None));
        // Nobody but the join needs them.
        w.t.release(c).unwrap();
        w.t.signal(a, OK).unwrap();
        w.camera.signal(n, status::CANCEL);
        assert_eq!(w.t.status(j), Ok(None), "failed, but not over");
        assert_eq!(w.region.told(), []);
        w.t.signal(b, OK).unwrap();
        let told = [(Core::Apps, j.number(), status::CANCEL)];
        assert_eq!(w.region.told(), told, "one has failed");
        assert_eq!(w.t.status(j), Ok(Some(status::CANCEL)));
        assert_eq!(w.region.entry(4)[2], 1, "the parts' reference is gone");
        assert_eq!(w.region.entry(4)[3], 1, "nobody waits any more");
        for h in [a, b, j] {
            w.t.release(h).unwrap();
        }
        w.camera.release(n);
        assert_eq!(w.region.taken(), []);
    }
}

#[test]
fn a_join_of_what_is_over() {
    let mut w = ready(1);
    let (a, b) = (w.t.create(0).unwrap(), w.t.create(0).unwrap());
    w.t.signal(a, status::ERROR).unwrap();
    let half = w.t.merge(&[a, b], 0).unwrap();
    assert_eq!(w.t.status(half), Ok(None));
    assert_eq!(w.region.entry(1)[4], 0, "nothing more to hear from it");
    w.t.signal(b, 70).unwrap();
    assert_eq!(w.t.status(half), Ok(Some(status::ERROR)));
    let whole = w.t.merge(&[b, a], 0).unwrap();
    assert_eq!(w.t.wait(whole), Ok(Some(status::ERROR)));
    let i = whole.number() as u16;
    assert_eq!(w.region.entry(i)[2], 1);
    w.t.release(whole).unwrap();
    assert!(!w.region.taken().contains(&i));
}

/// A join that nobody holds any more goes when its parts have ended.
#[test]
fn a_join_that_is_released_first() {
    let mut w = ready(1);
    let (a, b) = (w.t.create(0).unwrap(), w.t.create(0).unwrap());
    let j = w.t.merge(&[a, b], 0).unwrap();
    w.video.import(j.number(), true);
    assert!(w.video.wait(j.number()));
    w.video.release(j.number());
    w.t.release(j).unwrap();
    assert_eq!(w.region.taken(), [1, 2, 3]);
    w.t.signal(a, OK).unwrap();
    w.t.signal(b, OK).unwrap();
    assert_eq!(w.region.taken(), [1, 2]);
    assert_eq!(w.region.told(), [(Core::Iris, j.number(), OK)]);
}

#[test]
fn a_join_of_joins_gets_what_the_join_ended_with() {
    let mut w = ready(1);
    let f: Vec<_> = (0..4).map(|_| w.t.create(0).unwrap()).collect();
    let inner = w.t.merge(&f[..2], 0).unwrap();
    let outer = w.t.merge(&[inner, f[2], f[3]], 0).unwrap();
    assert_eq!(w.t.wait(outer), Ok(None));
    w.t.signal(f[2], OK).unwrap();
    w.t.signal(f[3], OK).unwrap();
    w.t.signal(f[0], status::ERROR).unwrap();
    w.t.signal(f[1], OK).unwrap();
    assert_eq!(w.t.status(inner), Ok(Some(status::ERROR)));
    let told = [(Core::Apps, outer.number(), status::ERROR)];
    assert_eq!(w.region.told(), told);
}

#[test]
fn joins_that_cannot_be() {
    let mut w = ready(1);
    let (a, b) = (w.t.create(0).unwrap(), w.t.create(0).unwrap());
    for parts in [&[] as &[Handle], &[a], &[a, b, a]] {
        assert_eq!(w.t.merge(parts, 0), invalid(Invalid::Parts));
    }
    let gone = w.t.create(0).unwrap();
    w.t.release(gone).unwrap();
    assert_eq!(w.t.merge(&[a, gone], 0), invalid(Invalid::Handle));
    for _ in 0..4 {
        w.t.merge(&[a, b], 0).unwrap();
    }
    let c = w.t.create(0).unwrap();
    let taken = w.region.taken();
    assert_eq!(w.t.merge(&[c, a], 0), invalid(Invalid::Parents));
    assert_eq!(w.region.taken(), taken);
    assert_eq!(w.region.entry(c.number() as u16)[4], 0);
    w.t.signal(a, OK).unwrap();
    w.t.merge(&[c, a], 0).expect("no place needed any more");
}

/// A part ends at every point of the call.
#[test]
fn a_part_ends_during_the_merge() {
    for seed in SEEDS {
        for early in 0..12 {
            let mut w = ready(seed);
            let (a, b) = (w.camera.create(), w.video.create());
            let parts = [w.t.import(a).unwrap(), w.t.import(b).unwrap()];
            for _ in 0..early {
                w.region.meanwhile(|| ());
            }
            let (camera, video) = (w.camera.clone(), w.video.clone());
            w.region.meanwhile(move || {
                camera.signal(a, status::ERROR);
            });
            w.region.meanwhile(move || {
                video.signal(b, OK);
            });
            let j = w.t.merge(&parts, 0).unwrap();
            // Whatever is left of them happens now.
            for _ in 0..14 {
                w.t.status(j).unwrap();
            }
            assert_eq!(w.t.status(j), Ok(Some(status::ERROR)), "{early}");
            w.t.release(j).unwrap();
            assert_eq!(w.region.taken(), [1, 2]);
        }
    }
}

/// A part takes its last place for another join between the check and the
/// link.
#[test]
fn a_part_that_fills_up_during_the_merge() {
    let mut w = ready(1);
    let (a, b) = (w.t.create(0).unwrap(), w.t.create(0).unwrap());
    // Two looks, the bit, the new entry, then the first part.
    for _ in 0..4 {
        w.region.meanwhile(|| ());
    }
    let r = w.region.clone();
    w.region.meanwhile(move || {
        for word in [4, 5] {
            r.set_remote(520 + 2 * STRIDE as usize + word * 4, 0x0fff_0fff);
        }
    });
    assert_eq!(w.t.merge(&[a, b], 0), invalid(Invalid::Parents));
    assert_eq!(w.region.taken(), [1, 2, 3], "one part still names it");
    w.t.signal(a, OK).unwrap();
    assert_eq!(w.region.taken(), [1, 2]);
}

// ---- locks that do not come back -----------------------------------------------

#[test]
fn a_lock_that_is_not_given_back() {
    let mut w = ready(1);
    let h = w.t.create(0).unwrap();
    w.camera.import(h.number(), true);
    w.camera.hold(1);
    let stuck = Error::Device(Fault::Lock(1));
    assert_eq!(w.t.wait(h), Err(stuck));
    assert_eq!(w.t.signal(h, OK), Err(stuck));
    assert_eq!(w.t.release(h), Err(stuck));
    w.region.crash(Core::Icp);
    w.t.recover(Core::Icp, |_| ()).unwrap();
    assert_eq!(w.t.status(h), Ok(Some(status::CRASHED)));
}

/// The entry goes back if the new fence cannot be written.
#[test]
fn no_lock_for_a_new_fence() {
    let mut w = ready(1);
    w.region.jam(1, true);
    assert_eq!(w.t.create(0), Err(Error::Device(Fault::Lock(1))));
    assert_eq!(w.region.taken(), []);
}

/// A join hears of its part once its lock is free, by whatever comes next.
#[test]
fn news_wait_for_a_lock() {
    for again in 0..3 {
        let mut w = ready(1);
        let (a, b) = (w.t.create(0).unwrap(), w.t.create(0).unwrap());
        let j = w.t.merge(&[a, b], 0).unwrap();
        let other = w.t.create(0).unwrap();
        let more = w.t.merge(&[a, other], 0).unwrap();
        assert_eq!(w.t.wait(j), Ok(None));
        w.t.signal(b, OK).unwrap();
        w.t.signal(other, OK).unwrap();
        w.region.jam(3, true);
        let stuck = Err(Error::Device(Fault::Lock(3)));
        assert_eq!(w.t.signal(a, OK), stuck);
        assert_eq!(w.t.status(a), Ok(Some(OK)), "it has ended all the same");
        assert_eq!(w.t.status(more), Ok(Some(OK)), "and so has the other");
        w.region.jam(3, false);
        assert_eq!(w.t.status(j), Ok(None));
        match again {
            0 => assert_eq!(w.t.signal(a, OK), invalid(Invalid::Signalled)),
            1 => w.t.recover(Core::Eva, |_| ()).unwrap(),
            _ => w.t.stand_in(Core::Soccp, a, OK).unwrap(),
        }
        assert_eq!(w.region.told(), [(Core::Apps, j.number(), OK)]);
    }
}

/// Twelve joins in a row, and each of them in three others.
#[test]
fn deep_joins() {
    let mut w = ready(1);
    let mut last = w.t.create(0).unwrap();
    let first = last;
    for _ in 0..8 {
        let done = w.t.create(0).unwrap();
        w.t.signal(done, OK).unwrap();
        for _ in 0..3 {
            w.t.merge(&[last, done], 0).unwrap();
        }
        last = w.t.merge(&[last, done], 0).unwrap();
    }
    assert_eq!(w.t.wait(last), Ok(None));
    w.t.signal(first, OK).unwrap();
    assert_eq!(w.region.told(), [(Core::Apps, last.number(), OK)]);
}

/// Nonsense among the joins of a part does no harm.
#[test]
fn joins_that_are_none() {
    let mut w = ready(1);
    let (a, free) = (w.t.create(0).unwrap(), 9);
    let plain = w.t.create(0).unwrap();
    let at = 520 + STRIDE as usize + 16;
    w.region.set_remote(at, 0xffff_1000);
    w.region
        .set_remote(at + 4, free << 16 | plain.number() & 0xffff);
    w.t.signal(a, OK).unwrap();
    assert_eq!(w.t.status(plain), Ok(None));
    assert_eq!(w.region.entry(2)[2], 1);
    assert_eq!(w.region.entry(9), [0; 12]);
}

// ---- crashes and hardware fences --------------------------------------------------

#[test]
fn a_crash_ends_what_the_processor_had() {
    for seed in SEEDS {
        let mut w = ready(seed);
        let own = w.camera.create();
        let shared = w.t.import(w.camera.create()).unwrap();
        let waits = w.t.create(0).unwrap();
        w.camera.import(waits.number(), true);
        assert!(w.camera.wait(waits.number()));
        w.video.import(waits.number(), true);
        assert!(w.video.wait(waits.number()));
        let over = w.t.create(0).unwrap();
        w.camera.import(over.number(), true);
        w.t.signal(over, OK).unwrap();
        let not_its = w.t.create(0).unwrap();
        let joined = w.t.merge(&[shared, not_its], 0).unwrap();
        w.camera.import(joined.number(), true);
        assert!(w.camera.wait(joined.number()));
        assert_eq!(w.t.wait(joined), Ok(None));

        w.region.crash(Core::Icp);
        w.t.recover(Core::Icp, |_| panic!("no hardware fences"))
            .unwrap();
        let crashed = status::CRASHED;
        // The dead one is not told.
        assert_eq!(w.region.told(), [(Core::Iris, waits.number(), crashed)]);
        assert!(!w.region.taken().contains(&(own as u16)));
        assert_eq!(w.t.status(shared), Ok(Some(crashed)));
        assert_eq!(w.t.status(over), Ok(Some(OK)));
        assert_eq!(w.t.status(not_its), Ok(None));
        assert_eq!(w.t.status(joined), Ok(None), "one part is not over");
        w.t.signal(not_its, OK).unwrap();
        assert_eq!(w.region.told(), [(Core::Apps, joined.number(), crashed)]);
        w.video.release(waits.number());
        for h in [shared, waits, over, not_its, joined] {
            w.t.release(h).unwrap();
        }
        assert_eq!(w.region.taken(), []);
        w.t.recover(Core::Icp, |_| ()).unwrap();
    }
}

/// Its fence is part of a join, and nobody else holds it.
#[test]
fn a_part_that_dies_with_its_processor() {
    let mut w = ready(1);
    let n = w.camera.create();
    let (a, b) = (w.t.import(n).unwrap(), w.t.create(0).unwrap());
    let j = w.t.merge(&[a, b], 0).unwrap();
    w.t.release(a).unwrap();
    w.t.signal(b, OK).unwrap();
    assert_eq!(w.t.wait(j), Ok(None));
    w.region.crash(Core::Icp);
    w.t.recover(Core::Icp, |_| ()).unwrap();
    let told = [(Core::Apps, j.number(), status::CRASHED)];
    assert_eq!(w.region.told(), told);
    assert_eq!(w.region.taken(), [2, 3]);
}

/// The others go on when one entry is locked by somebody else who is stuck.
#[test]
fn recovery_goes_on() {
    let mut w = ready(1);
    let all: Vec<_> = (0..3).map(|_| w.t.create(0).unwrap()).collect();
    for h in &all {
        w.camera.import(h.number(), true);
    }
    w.region.jam(2, true);
    let stuck = Err(Error::Device(Fault::Lock(2)));
    assert_eq!(w.t.recover(Core::Icp, |_| ()), stuck);
    assert_eq!(w.t.status(all[2]), Ok(Some(status::CRASHED)));
    w.region.jam(2, false);
    assert_eq!(w.t.status(all[1]), Ok(None));
    w.t.recover(Core::Icp, |_| ()).unwrap();
    assert_eq!(w.t.status(all[1]), Ok(Some(status::CRASHED)));
    assert_eq!(w.t.recover(Core::Apps, |_| ()), invalid(Invalid::Core));
}

#[test]
fn hardware_fences() {
    let mut w = ready(1);
    let (a, b, c) = (
        w.t.create(0).unwrap(),
        w.t.create(0).unwrap(),
        w.t.create(0).unwrap(),
    );
    assert_eq!(w.t.link_hardware(a, 0x77, true), Ok(None));
    assert_eq!(w.t.link_hardware(b, 0x88, false), Ok(None));
    assert_eq!(w.region.entry(1)[2..4], [2, 1 << 21 | 1 << 5 | 1]);
    assert_eq!(w.region.entry(1)[6], 0x77);
    assert_eq!(w.region.entry(2)[2..4], [2, 1 << 5 | 1]);
    w.t.signal(c, 65).unwrap();
    assert_eq!(w.t.link_hardware(c, 0x99, true), Ok(Some(65)));
    assert_eq!(w.region.entry(3)[2], 1);

    // The driver of the hardware fences ends one for the dead processor.
    w.region.crash(Core::Soccp);
    assert_eq!(w.t.stand_in(Core::Apps, b, 65), invalid(Invalid::Core));
    assert_eq!(w.t.stand_in(Core::Soccp, b, 1), invalid(Invalid::Status(1)));
    w.t.stand_in(Core::Soccp, b, status::from_hardware(1))
        .unwrap();
    assert_eq!(w.t.status(b), Ok(Some(status::CRASHED)));
    w.t.stand_in(Core::Soccp, b, OK).unwrap();
    assert_eq!(w.region.entry(2)[2], 1, "its reference goes once");
    let mut theirs = vec![];
    w.t.recover(Core::Soccp, |n| theirs.push(n)).unwrap();
    assert_eq!(theirs, [0x77]);
    assert_eq!(w.t.status(a), Ok(Some(status::CRASHED)));
    for h in [a, b, c] {
        w.t.release(h).unwrap();
    }
    assert_eq!(w.region.taken(), []);
}

#[test]
fn a_link_that_is_empty() {
    assert!(Region::new(0, 1).is_empty());
    assert!(!Region::phone(1).is_empty());
    let mut w = ready(1);
    assert_eq!(w.t.link().len(), LEN);
    let t = Table::new(Region::phone(1), STRIDE).unwrap();
    assert_eq!(t.into_link().accesses(), 0, "attaching touches nothing");
}

/// What the others left behind in an entry does not mislead.
#[test]
fn half_an_entry() {
    let mut w = ready(1);
    let word = |i: usize, w: usize| 520 + i * STRIDE as usize + w * 4;
    // A handle that nobody holds.
    w.region.set_remote(word(5, 1), 0x14_0005);
    assert_eq!(w.t.import(0x14_0005), invalid(Invalid::Handle));
    // The number of a hardware fence, which nobody checks.
    w.region.set_remote(word(1, 6), 0x77);
    let h = w.t.create(0).unwrap();
    assert_eq!(w.region.entry(1)[6], 0);
    // It has ended, and still says that the SoCCP waits.
    assert_eq!(w.t.link_hardware(h, 0x88, true), Ok(None));
    w.t.signal(h, OK).unwrap();
    w.region.set_remote(word(1, 3), 1 << 21 | 1 << 5 | 1);
    let none = |n| panic!("{n:#x} has heard of it");
    w.t.recover(Core::Soccp, none).unwrap();
    assert_eq!(w.t.status(h), Ok(Some(OK)));
}

/// A processor had more fences than there is room for news.
#[test]
fn a_crash_with_many_joins() {
    let mut w = ready(1);
    for _ in 0..12 {
        let h = w.t.import(w.camera.create()).unwrap();
        let other = w.t.create(0).unwrap();
        w.t.signal(other, OK).unwrap();
        for _ in 0..4 {
            let j = w.t.merge(&[h, other], 0).unwrap();
            assert_eq!(w.t.wait(j), Ok(None));
        }
    }
    w.region.crash(Core::Icp);
    w.t.recover(Core::Icp, |_| ()).unwrap();
    assert_eq!(w.region.told().len(), 48);
}

/// Two joins fail for reasons of their own. The later news count.
#[test]
fn the_order_of_news() {
    let mut w = ready(1);
    let f: Vec<_> = (0..3).map(|_| w.t.create(0).unwrap()).collect();
    let one = w.t.merge(&[f[0], f[1]], 0).unwrap();
    let two = w.t.merge(&[f[0], f[2]], 0).unwrap();
    let both = w.t.merge(&[one, two], 0).unwrap();
    w.t.signal(f[1], status::ERROR).unwrap();
    w.t.signal(f[2], status::CANCEL).unwrap();
    w.t.signal(f[0], OK).unwrap();
    assert_eq!(w.t.status(both), Ok(Some(status::CANCEL)));
}
