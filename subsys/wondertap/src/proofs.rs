//! Arithmetic invariants.
use super::*;

#[kani::proof]
fn tx_sequence_never_enters_fragment_bits() {
    let sequence: u16 = kani::any();
    let next = data::next_sequence(sequence);
    assert!(next < 4096);
    assert_eq!((next << 4) >> 4, next);
    assert_eq!(next, (sequence & 0xfff).wrapping_add(1) % 4096);
}

#[kani::proof]
fn ht_streams_are_implied_by_mcs() {
    let streams: u8 = kani::any();
    let mcs: u8 = kani::any();
    let rate = Fixed {
        preamble: Preamble::Ht,
        width: wlan::Width::Mhz40,
        guard: Guard::Auto,
        streams,
        mcs,
    };
    assert_eq!(
        rate.validate().is_ok(),
        mcs < 32 && streams == 1 + (mcs >> 3)
    );
}

#[kani::proof]
fn version_zero_hides_reserved_bits() {
    let bits: u32 = kani::any();
    let caps = Capabilities {
        version: profile::HOST,
        layout: 0,
        bits,
        switch_us: 0,
    };
    assert_eq!(caps.features().unwrap().0, bits % 32768);
    assert_eq!(
        caps.streams().unwrap().unwrap_or(0),
        (bits / 32768 % 16) as u8
    );
}
