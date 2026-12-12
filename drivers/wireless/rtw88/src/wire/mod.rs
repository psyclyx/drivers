//! On-the-wire formats, pure encode/decode over bytes: usable without the
//! driver (a packet-capture reader or a fuzzer wants these alone).
//!
//! | Module | Linux | Contents |
//! |--------|-------|----------|
//! | [`bd`] | `pci.h` | TX and RX buffer descriptors, the RX tag sequence |
//! | [`txdesc`] | `tx.h`, `tx.c` | the TX packet descriptor in front of every frame, H2C and reserved page |
//! | [`rxdesc`] | `rx.h`, `rx.c` | the RX packet descriptor and Linux's validity checks |
//! | [`fw`] | `fw.h`, `mac.c`, `main.c` | the firmware file (3081 and legacy 8051 headers), download parts |
//! | [`h2c`] | `fw.h`, `fw.c` | H2C mailbox commands, H2C packets, C2H events, the hardware feature report |
//! | [`efuse`] | `efuse.c`, `rtw8*.h` | the physical-to-logical e-fuse map and the fields the transport reads |

pub mod bd;
pub mod efuse;
pub mod fw;
pub mod h2c;
pub mod rxdesc;
pub mod txdesc;

/// A little-endian `u32` at `at` (callers bound `at + 4 <= b.len()`).
#[inline]
pub(crate) const fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// A little-endian `u16` at `at`.
#[inline]
pub(crate) const fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

/// Bits `hi..=lo` of `w`.
#[inline]
pub(crate) const fn bits(w: u32, hi: u32, lo: u32) -> u32 {
    (w >> lo) & (u32::MAX >> (31 - (hi - lo)))
}

/// `v` placed in bits `hi..=lo` (excess bits dropped).
#[inline]
pub(crate) const fn put(v: u32, hi: u32, lo: u32) -> u32 {
    (v & (u32::MAX >> (31 - (hi - lo)))) << lo
}
