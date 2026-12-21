//! Descriptor bounds, packed context words and retirement invariants.
use crate::{Arbitration, Config, Fifo, List, queue};

#[kani::proof]
fn descriptor_fields() {
    let base = kani::any::<u64>();
    let n = kani::any::<usize>();
    let tag = kani::any::<u8>();
    let arb = kani::any::<bool>();
    let r = List::new(base, n, tag, arb);
    assert_eq!(
        r.is_ok(),
        base < 1 << 32
            && n > 0
            && n <= 1 << 20
            && base % 4 == 0
            && n % 4 == 0
            && base + n as u64 <= 1 << 32
    );
    if let Ok(l) = r {
        assert_eq!(l.base as u64, base);
        assert_eq!(l.bytes(), n);
        assert_eq!((l.word >> 20) & 15, u32::from(arb));
        assert_eq!((l.word >> 24) as u8, tag);
    }
}

#[kani::proof]
fn packed_context_fields() {
    let n = kani::any::<usize>();
    kani::assume(n < 4);
    let f = Fifo::ALL[n];
    let w = kani::any::<u32>();
    assert_eq!(u32::from(f.tag(w)), (w >> (8 * n)) & 255);
    assert_eq!(u32::from(f.pending(w)), (w >> (16 * (n % 2))) & 511);
    assert_eq!(f.pending_reg().offset, 0x6c + n / 2 * 4);
}

#[kani::proof]
#[kani::unwind(6)]
fn arena_and_reset() {
    let mut cfg = Config::new(Arbitration::RoundRobin, kani::any());
    cfg.depths = kani::any();
    cfg.priority_group = kani::any();
    let mut n = 0;
    let mut active = 0;
    let mut valid = true;
    for i in 0..4 {
        let d = cfg.depths[i];
        valid &= d != 1 && d <= 256;
        n += usize::from(d);
        if d > 0 {
            active |= 1 << i;
        }
    }
    assert_eq!(cfg.reset(), 1 | (active << 3));
    assert_eq!(cfg.core() >> 20, u32::from(cfg.priority_group));
    let r = cfg.bytes();
    assert_eq!(
        r.is_ok(),
        valid
            && n != 0
            && cfg.slot_bytes >= 12
            && cfg.slot_bytes <= 1 << 20
            && cfg.slot_bytes % 4 == 0
    );
    if let Ok(bytes) = r {
        assert_eq!(bytes, cfg.slot_bytes * n);
        assert!(bytes <= 1 << 30);
    }
}

#[kani::proof]
fn coalesced_retirement() {
    let depth = kani::any::<u32>();
    let head = kani::any::<u32>();
    let used = kani::any::<u32>();
    kani::assume(depth >= 2 && depth <= 256 && head < depth && used < depth);
    queue::prove_retire(depth, head, used, kani::any());
}
