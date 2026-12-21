//! Wire invariants.
use crate::Stream;
#[kani::proof]
fn overlap() {
    let a = Stream {
        id: kani::any(),
        mask: kani::any(),
    };
    let b = Stream {
        id: kani::any(),
        mask: kani::any(),
    };
    assert_eq!(a.overlaps(b), b.overlaps(a));
    assert_eq!(a.normalized().overlaps(b), a.overlaps(b));
    if a.overlaps(b) {
        let hit = Stream::exact(a.normalized().id | b.normalized().id);
        assert!(hit.overlaps(a) && hit.overlaps(b));
    }
}
#[kani::proof]
fn tlbi_layout() {
    let asid: u16 = kani::any();
    let va: u64 = kani::any::<u64>() & 0x0000_ffff_ffff_ffff;
    let op = crate::wire::invalidate_va(asid, va);
    assert_eq!(op >> 48, u64::from(asid));
    assert_eq!((op << 16) >> 4, va & !4095);
}

#[kani::proof]
fn geometry() {
    let ids = crate::Ids {
        id0: kani::any(),
        id1: kani::any(),
        id2: kani::any(),
    };
    let bytes: usize = kani::any();
    if let Ok(caps) = ids.decode(bytes) {
        assert!(caps.banks > caps.s2 && caps.banks <= 128);
        assert!(caps.bank(caps.banks) <= bytes);
        assert!(caps.ias <= 48 && caps.oas <= 48 && caps.pa <= 48);
        let bank: u8 = kani::any();
        if let Ok(cfg) = caps.domain(bank, true, false) {
            assert!(cfg.ias <= 39 && cfg.asid <= 128 && cfg.oas <= caps.pa);
        }
    }
}
#[kani::proof]
fn hardware_translation() {
    let par: u64 = kani::any();
    let va: u64 = kani::any();
    if let Ok(pa) = crate::wire::translated(par, va) {
        assert_eq!(par & 1, 0);
        assert_eq!(pa & 4095, va & 4095);
        assert_eq!(pa >> 12, (par >> 12) & 0x000f_ffff_ffff);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn policy_agreement() {
    use crate::{Actlr, Ids, Policy};
    let caps = Ids {
        id0: 1 << 30 | 1 << 27 | 13 << 9 | 8,
        id1: 1 << 28 | 4,
        id2: 1 << 15 | 1 << 12 | 5 << 8 | 2 << 4 | 2,
    }
    .decode(0x8000)
    .unwrap();
    let key = || Stream {
        id: kani::any::<u16>() & 8191,
        mask: kani::any::<u16>() & 8191,
    };
    let stream = key();
    let a = Actlr {
        stream: key(),
        value: kani::any::<u16>().into(),
    };
    let b = Actlr {
        stream: key(),
        value: kani::any::<u16>().into(),
    };
    let base = Policy::DEFAULT;
    let result = base.for_group(caps, &[stream], &[a, b]);
    assert_eq!(result, base.for_group(caps, &[stream], &[b, a]));
    let x = a.stream.overlaps(stream);
    let y = b.stream.overlaps(stream);
    assert_eq!(result.is_err(), x && y && a.value != b.value);
    if let Ok(p) = result {
        assert_eq!(
            p.actlr,
            if x {
                Some(a.value)
            } else if y {
                Some(b.value)
            } else {
                None
            }
        );
    }
}
