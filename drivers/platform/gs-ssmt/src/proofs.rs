//! Symbolic checks for addressing, masks and attribute boundaries.

use crate::{Aperture, Config, Field, Mode, Policy, Rule, Setting, prefix, stream};

#[kani::proof]
fn prefix_selects_exact_indices() {
    let count: u8 = kani::any();
    let index: u8 = kani::any();
    let one = stream(index);
    assert_eq!(one != 0, index < 128);
    assert_eq!(one & prefix(count) != 0, index < count && count <= 128);
    assert!(one & one.wrapping_sub(1) == 0);
}

fn field() -> Field {
    match kani::any::<u8>() {
        0 => Field::ReadVid,
        1 => Field::WriteVid,
        2 => Field::ReadPid,
        3 => Field::WritePid,
        4 => Field::AxCache,
        5 => Field::ReadAllocate,
        _ => Field::WriteAllocate,
    }
}
#[kani::proof]
fn disjoint_dword_banks() {
    let page = match kani::any::<u8>() {
        0 => Aperture::Full,
        1 => Aperture::Identity(Mode::Clamp),
        _ => Aperture::Cache,
    };
    let a = field();
    let b = field();
    let i = kani::any();
    let j = kani::any();
    if let Some(r) = a.reg(page, i) {
        assert!(i < 128);
        assert_eq!(r.offset % 4, 0);
        assert!(r.offset + 4 <= page.bytes());
        if let Some(s) = b.reg(page, j) {
            assert_eq!(r.offset == s.offset, a == b && i == j);
        }
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn fixed_id_masks_enforced() {
    let vids: u128 = kani::any();
    let pids: u64 = kani::any();
    let vid: u8 = kani::any();
    let pid: u8 = kani::any();
    let policy = Policy {
        read_vid: Setting::Fixed(vid),
        write_pid: Setting::Fixed(pid),
        ..Policy::KEEP
    };
    let cfg = Config::full(1, vids, pids);
    let valid_vid = vid < 128 && vids >> vid & 1 != 0;
    let valid_pid = pid < 64 && pids >> pid & 1 != 0;
    assert_eq!(
        cfg.check(Some(Mode::Client), &[Rule::new(1, policy)])
            .is_ok(),
        valid_vid && valid_pid
    );
}

#[kani::proof]
#[kani::unwind(10)]
fn no_stream_overwrite() {
    let owned: u128 = kani::any();
    let cfg = Config::cache(owned, 0);
    let a: u128 = kani::any();
    let b: u128 = kani::any();
    let p = Policy::client_allocation();
    let result = cfg.check(None, &[Rule::new(a, p), Rule::new(b, p)]);
    assert_eq!(
        result.is_ok(),
        a != 0 && b != 0 && a & b == 0 && (a | b) & !owned == 0
    );
    if let Ok(active) = result {
        assert_eq!(active.streams(Field::WriteAllocate), a | b);
        assert_eq!(active.streams(Field::ReadAllocate), a | b);
        assert_eq!(active.streams(Field::ReadPid), 0);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn attributes_stay_in_field() {
    let cache: u8 = kani::any();
    let allocate: u8 = kani::any();
    let p = Policy {
        axcache: Setting::Fixed(cache),
        read_allocate: Setting::Fixed(allocate),
        ..Policy::KEEP
    };
    let cfg = Config::cache(1, 0);
    let valid = cfg.check(None, &[Rule::new(1, p)]).is_ok();
    assert_eq!(valid, cache <= 15 && allocate <= 3);
    assert_ne!(p.axcache.word(), Setting::Pass.word());
    assert_ne!(p.read_allocate.word(), Setting::Pass.word());
}
