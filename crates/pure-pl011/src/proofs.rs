//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Symbolic widths are
//! bounded before any arithmetic on them.

#![allow(dead_code)]

use crate::io::RxByte;
use crate::regs::{Dr, Ifls, Irq, LcrH};
use crate::wire::baud::Divisor;
use crate::wire::line::{DataBits, LineControl, Parity, StopBits};

/// Splitting a quotient into `IBRD`/`FBRD` and recombining is the
/// identity for every quotient that fits, and fails exactly when `IBRD`
/// would overflow.
#[kani::proof]
fn divisor_split_roundtrip() {
    let q: u32 = kani::any();
    match Divisor::from_quot(q) {
        Some(d) => {
            assert!(q >> 6 <= 0xffff);
            assert_eq!(d.to_quot(), q);
            assert!(d.fbrd < 64);
        }
        None => assert!(q >> 6 > 0xffff),
    }
}

// `Divisor::for_baud`'s rounding bound (`|4·clk − q·baud| ≤ baud / 2`) is
// not proven here: with the clock or the rate symbolic it is an equivalence
// of 64-bit division circuits that CBMC does not settle in reasonable time
// (over 20 minutes for a symbolic clock at the 30 termios rates). The
// `wire::baud` proptest `divisor_roundtrip_and_accuracy` checks it over
// arbitrary clocks and rates; `divisor_split_roundtrip` below proves the
// `IBRD`/`FBRD` split exactly.

/// The line-control word round-trips every setting and never sets `BRK`.
#[kani::proof]
fn line_control_roundtrip() {
    let db: u8 = kani::any();
    let sb: bool = kani::any();
    let p: u8 = kani::any();
    let fifo: bool = kani::any();
    kani::assume(db < 4 && p < 5);
    let l = LineControl {
        data_bits: DataBits::from_wlen(u32::from(db)),
        stop_bits: if sb { StopBits::Two } else { StopBits::One },
        parity: match p {
            0 => Parity::None,
            1 => Parity::Odd,
            2 => Parity::Even,
            3 => Parity::Mark,
            _ => Parity::Space,
        },
        fifo,
    };
    let w = l.encode();
    assert!(!w.is_set(LcrH::BRK));
    assert_eq!(LineControl::decode(w), l);
    assert_eq!(w.get(LcrH::WLEN), u32::from(db));
    assert!(l.frame_bits() >= 7 && l.frame_bits() <= 12);
    // Decoding any word and re-encoding it keeps every field but BRK;
    // with parity off, EPS and SPS are don't-care and come back clear.
    let raw: u32 = kani::any();
    kani::assume(raw < 256);
    let back = LineControl::decode(LcrH(raw)).encode();
    let keep = if raw & LcrH::PEN.mask() != 0 {
        0xfe
    } else {
        0x78
    };
    assert_eq!(back.0, raw & keep);
}

/// The receive data word decodes to exactly its bits.
#[kani::proof]
fn rx_byte_decode() {
    let raw: u32 = kani::any();
    let b = RxByte::from_dr(Dr(raw));
    assert_eq!(u32::from(b.data), raw & 0xff);
    assert_eq!(b.framing_error, raw & (1 << 8) != 0);
    assert_eq!(b.parity_error, raw & (1 << 9) != 0);
    assert_eq!(b.brk, raw & (1 << 10) != 0);
    assert_eq!(b.overrun, raw & (1 << 11) != 0);
    assert_eq!(b.has_error(), raw & 0xf00 != 0);
}

/// The interrupt-set algebra and the `IFLS` trigger decode.
#[kani::proof]
fn irq_sets_and_ifls() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    kani::assume(a < 0x800 && b < 0x800);
    let (x, y) = (Irq(a), Irq(b));
    assert_eq!(x.or(y).0, a | b);
    assert_eq!(x.and(y).0, a & b);
    assert_eq!(x.minus(y).0, a & !b);
    assert_eq!(x.is_empty(), a == 0);
    assert!(
        x.minus(Irq::SELF_CLEARING)
            .and(Irq::SELF_CLEARING)
            .is_empty()
    );
    let sel: u32 = kani::any();
    kani::assume(sel < 64);
    let f = Ifls(sel);
    match f.rx_eighths() {
        Some(e) => assert!(e >= 1 && e <= 7 && (sel >> 3) <= 4),
        None => assert!((sel >> 3) >= 5),
    }
    match f.tx_eighths() {
        Some(e) => assert!(e >= 1 && e <= 7 && (sel & 7) <= 4),
        None => assert!((sel & 7) >= 5),
    }
}
