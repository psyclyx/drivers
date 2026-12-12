//! Kani harnesses for the bounded pure functions (`scripts/kani.sh -p eth`).

use crate::frame::{tci, tci_dei, tci_pcp, tci_vid};
use crate::ip::{checksum, ones_sum};
use crate::mii::{ADVERTISE_PAUSE_ASYM, ADVERTISE_PAUSE_CAP};
use crate::pause::{FcMode, advertise, resolve, resolve_ieee};
use crate::{MacAddr, crc};

fn any_mode() -> FcMode {
    match kani::any::<u8>() % 4 {
        0 => FcMode::None,
        1 => FcMode::RxPause,
        2 => FcMode::TxPause,
        _ => FcMode::Full,
    }
}

/// `is_valid` is exactly "unicast and not zero", for every address.
#[kani::proof]
fn mac_valid_is_unicast_nonzero() {
    let a: [u8; 6] = kani::any();
    let m = MacAddr(a);
    assert_eq!(m.is_valid(), a[0] & 1 == 0 && a != [0; 6]);
    assert!(!m.is_broadcast() || m.is_multicast());
}

/// Two ends advertising what they request resolve to matching
/// directions (what one sends the other honours), for every pair.
#[kani::proof]
fn pause_resolution_symmetric() {
    let (a, b) = (any_mode(), any_mode());
    let ra = resolve_ieee(advertise(a), advertise(b));
    let rb = resolve_ieee(advertise(b), advertise(a));
    assert_eq!(ra.tx_pause(), rb.rx_pause());
    assert_eq!(ra.rx_pause(), rb.tx_pause());
}

/// Intel's resolution never sends PAUSE the standard would not, and is
/// `Full` exactly when both sides advertise PAUSE and we asked for it,
/// for every advertisement word pair.
#[kani::proof]
fn intel_pause_resolution_bounds() {
    let (adv, lpa): (u16, u16) = (kani::any(), kani::any());
    let req = any_mode();
    let strict: bool = kani::any();
    let r = resolve(req, strict, adv, lpa);
    let both = adv & lpa & ADVERTISE_PAUSE_CAP != 0;
    assert_eq!(r == FcMode::Full, both && req == FcMode::Full);
    if r.tx_pause() {
        assert!(resolve_ieee(adv, lpa).tx_pause());
    }
    if strict && adv & (ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM) == 0 {
        assert_eq!(r, FcMode::None);
    }
}

/// A TCI decodes to the fields it was built from.
#[kani::proof]
fn tci_roundtrip() {
    let pcp: u8 = kani::any();
    let dei: bool = kani::any();
    let vid: u16 = kani::any();
    kani::assume(pcp < 8 && vid < 4096);
    let t = tci(pcp, dei, vid);
    assert_eq!((tci_pcp(t), tci_dei(t), tci_vid(t)), (pcp, dei, vid));
}

/// A checksum stored in a zeroed field makes the buffer verify, for
/// every 8-byte buffer with its checksum at bytes 2..4.
#[kani::proof]
#[kani::unwind(10)]
fn checksum_verifies() {
    let mut b: [u8; 8] = kani::any();
    b[2] = 0;
    b[3] = 0;
    let c = checksum(&b).to_be_bytes();
    b[2] = c[0];
    b[3] = c[1];
    assert_eq!(ones_sum(&b, 0), 0xffff);
}

/// `ether_crc` is the bit-reversal of `ether_crc_le`, and appending the
/// FCS leaves the CRC residue, for every 2-byte frame.
#[kani::proof]
#[kani::unwind(10)]
fn fcs_residue() {
    let d: [u8; 2] = kani::any();
    assert_eq!(crc::ether_crc(&d), crc::ether_crc_le(&d).reverse_bits());
    let f = crc::fcs(&d).to_le_bytes();
    let all = [d[0], d[1], f[0], f[1], f[2], f[3]];
    assert_eq!(crc::ether_crc_le(&all), 0xdebb_20e3);
}

/// Key and table packing: every byte of 16 symbolic bytes reads back
/// from its dword, and each dword is the little-endian chunk.
#[kani::proof]
#[kani::unwind(17)]
fn rss_dwords_round_trip() {
    let b: [u8; 16] = kani::any();
    let w = crate::rss::le_dwords::<4>(&b);
    let i: usize = kani::any();
    kani::assume(i < 16);
    assert_eq!(crate::rss::dword_byte(&w, i), b[i]);
    let j: usize = kani::any();
    kani::assume(j < 4);
    assert_eq!(
        w[j],
        u32::from_le_bytes([b[4 * j], b[4 * j + 1], b[4 * j + 2], b[4 * j + 3]])
    );
    assert_eq!(crate::rss::le_dword(&b, 4), 0);
}

/// The default table names a queue below `rings` (or 0) in every entry,
/// round robin.
#[kani::proof]
#[kani::unwind(17)]
fn rss_indir_table_in_range() {
    let rings: u32 = kani::any();
    kani::assume(rings <= 256);
    let t = crate::rss::indir_table::<16>(rings);
    let i: usize = kani::any();
    kani::assume(i < 16);
    assert!(rings == 0 || u32::from(t[i]) < rings);
    assert_eq!(
        u32::from(t[i]),
        crate::rss::indir_default(i as u32, rings) & 0xff
    );
}
