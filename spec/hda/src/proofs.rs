//! Kani bounded proofs for the codecs.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Each harness states a
//! property over all inputs of the given bit width; symbolic widths are
//! bounded before any arithmetic on them.

use crate::bdl::{BDL_ENTRY_SIZE, BdlEntry};
use crate::format::{RATE_TABLE, StreamFormat};

/// A BDL entry round-trips through its 16 bytes.
#[kani::proof]
fn bdl_entry_roundtrip() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let ioc: bool = kani::any();
    let e = BdlEntry::new(addr, len, ioc);
    assert_eq!(BdlEntry::from_le_bytes(e.to_le_bytes()), e);
}

/// Every 16 bytes decode to an entry whose encoding differs from them only
/// in the reserved flag bits (bits 1..32 of the last dword).
#[kani::proof]
fn bdl_entry_bytes_layout() {
    let b: [u8; BDL_ENTRY_SIZE] = kani::any();
    let e = BdlEntry::from_le_bytes(b);
    let back = e.to_le_bytes();
    let mut i = 0;
    while i < 12 {
        assert!(back[i] == b[i]);
        i += 1;
    }
    assert!(back[12] == b[12] & 1);
    assert!(back[13] == 0 && back[14] == 0 && back[15] == 0);
    assert!(e.ioc == (b[12] & 1 != 0));
}

/// `StreamFormat::pcm` accepts exactly what `snd_hdac_stream_format`
/// accepts and decodes back to its inputs; `rate()` is the base/mult/div
/// formula for every word.
#[kani::proof]
#[kani::unwind(14)]
fn stream_format_roundtrip() {
    let ch: u8 = kani::any();
    let bits: u8 = kani::any();
    let idx: usize = kani::any();
    kani::assume(idx < RATE_TABLE.len());
    let rate = RATE_TABLE[idx].hz;
    let f = StreamFormat::pcm(ch, bits, rate);
    let valid = (1..=16).contains(&ch) && matches!(bits, 8 | 16 | 20 | 24 | 32);
    assert_eq!(f.is_some(), valid);
    if let Some(f) = f {
        assert_eq!(f.channels(), ch);
        assert_eq!(f.bits(), Some(bits));
        assert_eq!(f.rate(), rate);
        assert!(!f.is_non_pcm());
        assert_eq!(f.rate_entry().map(|e| e.hz), Some(rate));
    }
    let raw: u16 = kani::any();
    let g = StreamFormat(raw);
    let base = if raw & (1 << 14) != 0 { 44100 } else { 48000 };
    let mult = u32::from((raw >> 11) & 7) + 1;
    let div = u32::from((raw >> 8) & 7) + 1;
    assert_eq!(g.rate(), base * mult / div);
    assert_eq!(g.channels(), (raw & 0xf) as u8 + 1);
}
