//! Descriptor, register and offset invariants.
use crate::{
    Caps, Config,
    regs::{ARCACHE, AXI_MASK, SCT_GAT_MODE},
    wire::{self, Entry},
};
use hw::AmbaId;

#[kani::proof]
fn entries() {
    let addr: u64 = kani::any();
    let kind = match kani::any::<u8>() % 3 {
        0 => Entry::Normal,
        1 => Entry::Last,
        _ => Entry::Link,
    };
    let result = wire::entry(addr, kind);
    assert_eq!(result.is_ok(), addr < 1 << 40 && addr % 4096 == 0);
    if let Ok(desc) = result {
        assert_eq!(u64::from(desc >> 4) << 12, addr);
        assert_eq!(desc & 15, kind as u32);
    }
}
/// `usize::div_ceil`: the one multiple of `d` in `n..n + d`, divided. Solvers
/// are slow at finding a quotient and quick at checking one.
fn div_ceil(n: usize, d: usize) -> usize {
    assert!(d != 0 && n <= usize::MAX - d);
    let q: usize = kani::any();
    let multiple = q.checked_mul(d);
    kani::assume(multiple.is_some_and(|m| m >= n && m - n < d));
    q
}

/// The tables have room for every page and no table is there for nothing:
/// each but the last gives one of its 1024 words to a link.
#[kani::proof]
#[kani::stub(usize::div_ceil, div_ceil)]
fn chains() {
    let pages: u32 = kani::any();
    kani::assume(pages > 0);
    let space = wire::table_size(pages as usize).unwrap();
    let tables = space / 4096;
    assert!(space % 4096 == 0);
    assert!(tables * 1023 >= pages as usize - 1);
    assert!(tables == 1 || tables * 1023 - (pages as usize - 1) < 1023);
}
#[kani::proof]
fn rings() {
    let (capacity, read, write, full): (usize, usize, usize, bool) = kani::any();
    if let Ok(bytes) = wire::captured(capacity, read, write, full) {
        assert!(capacity != 0 && read < capacity && write < capacity);
        assert!(bytes <= capacity && bytes % 4 == 0);
        if full {
            assert_eq!(bytes, capacity)
        } else if write >= read {
            assert_eq!(bytes, write - read)
        } else {
            assert_eq!(bytes - write, capacity - read)
        }
    }
}
#[kani::proof]
fn attributes() {
    let restore: bool = kani::any();
    let caps = Caps::decode(
        AmbaId(if restore { 0x000b_b9e8 } else { 0x000b_b961 }),
        0x440,
    )
    .unwrap();
    let cfg = Config {
        burst: kani::any(),
        ..Config::CIRCULAR
    };
    let old: u32 = kani::any();
    let sg: bool = kani::any();
    let result = cfg.axi(caps, old, sg);
    assert_eq!(result.is_ok(), cfg.burst < 16);
    if let Ok(word) = result {
        let mask = AXI_MASK | if restore { ARCACHE } else { 0 };
        assert_eq!(word & !mask, old & !mask);
        assert_eq!(word >> 8 & 15, u32::from(cfg.burst));
        assert_eq!(word & SCT_GAT_MODE != 0, sg);
        if restore {
            assert_eq!(word & ARCACHE, ARCACHE)
        }
    }
}

#[kani::proof]
fn peer_aperture() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let bits: u8 = kani::any();
    kani::assume((32..=52).contains(&bits));
    let alignment = if kani::any() { 16 } else { 32 };
    if let Ok(base) = crate::storage::span(addr, bits, alignment, len as usize) {
        assert_eq!(base, addr);
        assert!(base % (alignment as u64) == 0);
        assert!(len > 0 && len as usize % alignment == 0);
        assert!(base + u64::from(len) <= 1u64 << bits);
    }
}
