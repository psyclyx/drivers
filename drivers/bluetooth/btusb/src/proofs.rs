//! Kani bounded proofs: reassembly, the id-match rules, the binding's
//! request type, the ATH3012 rule, the SCO altsetting policy and the CSR
//! clone test. Run with `scripts/kani.sh -p halos-btusb`.

#![allow(dead_code)]

use crate::bind::{AirMode, isoc_alt};
use crate::quirks::{BtUsbFlags, DeviceIds, InterfaceIds, Match, Params, ath3012_binds, binding};
use crate::reasm::{Fed, Reassembler};
use crate::setup::{CSR_CLONE_CLEAR, CSR_CLONE_SET, csr_detected, csr_is_fake};
use bt_hci::Quirks;
use bt_hci::wire::PacketType;
use bt_hci::wire::rp::LocalVersion;
use hw::ByteSource;

/// An event with up to 4 bytes of payload split at any point reassembles to
/// itself, and the reassembler is empty afterwards. This proof has the
/// lengths up to 2, the next one 3 and 4. The pairs of a length and a cut are
/// taken one by one: copies of an unknown length are slow.
#[kani::proof]
#[kani::unwind(8)]
fn short_event_any_split() {
    for plen in 0..=2 {
        event_any_split(plen);
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn long_event_any_split() {
    for plen in 3..=4 {
        event_any_split(plen);
    }
}

fn event_any_split(plen: u8) {
    for cut in 0..=2 + usize::from(plen) {
        event_split(plen, cut);
    }
}

fn event_split(plen: u8, cut: usize) {
    let b: [u8; 5] = kani::any();
    let e = [b[0], plen, b[1], b[2], b[3], b[4]];
    let total = 2 + usize::from(plen);
    let mut r: Reassembler<8> = Reassembler::new(PacketType::Event);
    let (n1, f1) = r.feed(&e[..], 0, cut);
    assert_eq!(n1, cut);
    if cut == total {
        assert_eq!(f1, Fed::Complete);
    } else {
        assert_eq!(f1, Fed::NeedMore);
        let (n2, f2) = r.feed(&e[..], cut, total - cut);
        assert_eq!(n2, total - cut);
        assert_eq!(f2, Fed::Complete);
    }
    assert_eq!(r.frame().unwrap(), &e[..total]);
    r.consume();
    assert_eq!(r.pending(), 0);
}

/// One piece of a packet of any kind but a command, from any state between
/// two pieces, out of a transfer of any length and content: it reads inside
/// the transfer, takes at least a byte, and leaves a state that is valid
/// again. So over any stream, however it is split, the 8-byte buffer never
/// overflows and a complete frame is exactly header and announced payload.
#[kani::proof]
#[kani::unwind(9)]
fn acl_never_overflows() {
    let kind = match kani::any::<u8>() {
        0 => PacketType::Event,
        1 => PacketType::Acl,
        2 => PacketType::Sco,
        _ => PacketType::Iso,
    };
    let mut r: Reassembler<8> = Reassembler::any(kind);
    let (off, len): (usize, usize) = (kani::any(), kani::any());
    kani::assume(len > 0);
    let Some(end) = off.checked_add(len) else {
        return;
    };
    let before = r.pending();
    match r.take(&AnyBytes(end), off, len) {
        Some(n) => {
            assert!(n >= 1 && n <= len && r.pending() == before + n);
            assert!(r.is_valid());
        }
        None => {
            r.reset();
            assert!(r.is_valid());
        }
    }
    if let Some(frame) = r.frame() {
        let payload = kind.payload_len(frame).unwrap();
        assert_eq!(frame.len(), kind.header_len() + payload);
    }
}

/// This many bytes, any at all.
struct AnyBytes(usize);

impl ByteSource for AnyBytes {
    fn len(&self) -> usize {
        self.0
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        assert!(offset <= self.0 && dst.len() <= self.0 - offset);
        dst.fill_with(kani::any);
    }
}

/// `usb_match_one_id`: an interface-class row without a vendor never
/// matches a vendor-specific device; a device row matches exactly its ids.
#[kani::proof]
fn match_rules() {
    let d = DeviceIds {
        vendor: kani::any(),
        product: kani::any(),
        bcd_device: kani::any(),
        class: kani::any(),
        sub_class: kani::any(),
        protocol: kani::any(),
    };
    let i = InterfaceIds {
        number: kani::any(),
        class: kani::any(),
        sub_class: kani::any(),
        protocol: kani::any(),
    };
    let (c, s, p): (u8, u8, u8) = (kani::any(), kani::any(), kani::any());
    if Match::InterfaceInfo(c, s, p).matches(&d, &i) {
        assert!(d.class != 0xff && i.class == c && i.sub_class == s && i.protocol == p);
    }
    let (v, pr): (u16, u16) = (kani::any(), kani::any());
    assert_eq!(
        Match::Device(v, pr).matches(&d, &i),
        d.vendor == v && d.product == pr
    );
}

/// The command request type is always one of Linux's three, AMP never
/// claims the SCO interface, and the `reset` parameter alone decides
/// `RESET_ON_CLOSE` absent the CSR/Digianswer rules.
#[kani::proof]
fn binding_shape() {
    let f = BtUsbFlags(kani::any());
    let d = DeviceIds {
        vendor: kani::any(),
        product: kani::any(),
        bcd_device: kani::any(),
        class: 0xe0,
        sub_class: 1,
        protocol: 1,
    };
    let reset: bool = kani::any();
    let b = binding(
        f,
        &d,
        &Params {
            reset,
            ..Params::LINUX
        },
    );
    assert!(b.cmdreq_type == 0x20 || b.cmdreq_type == 0x21 || b.cmdreq_type == 0x40);
    if f.contains(BtUsbFlags::AMP) {
        assert!(!b.isoc);
    }
    if !f.intersects(BtUsbFlags::CSR.with(BtUsbFlags::DIGIANSWER)) {
        assert_eq!(b.quirks.contains(bt_hci::Quirks::RESET_ON_CLOSE), !reset);
    }
}

/// `btusb_probe`'s ATH3012 rule.
#[kani::proof]
fn ath3012_rule() {
    let bcd: u16 = kani::any();
    let rom: Option<u32> = if kani::any() { Some(kani::any()) } else { None };
    let binds = ath3012_binds(bcd, rom);
    if bcd > 1 {
        assert!(binds);
    } else {
        assert_eq!(binds, rom.is_some_and(|v| v < 0x1_0000));
    }
}

/// `btusb_work`'s altsetting is 0 exactly without SCO links, one of
/// 2/4/5 for 16-bit CVSD, and one of 1/3/6 for transparent.
#[kani::proof]
fn isoc_alt_policy() {
    let n: u8 = kani::any();
    let cvsd: bool = kani::any();
    let v: u16 = kani::any();
    let alt = isoc_alt(
        n,
        if cvsd {
            AirMode::Cvsd
        } else {
            AirMode::Transparent
        },
        v,
        kani::any(),
        kani::any(),
        kani::any(),
    );
    assert_eq!(alt == 0, n == 0);
    if n > 0 && cvsd && v & 0x20 != 0 {
        assert!(alt == 2 || alt == 4 || alt == 5);
    }
    if n > 0 && !cvsd {
        assert!(alt == 1 || alt == 3 || alt == 6);
    }
}

/// `btusb_setup_csr`: anything not reporting CSR with matching build
/// numbers is a clone.
#[kani::proof]
fn csr_rule() {
    let v = LocalVersion {
        status: 0,
        hci_ver: kani::any(),
        hci_rev: kani::any(),
        lmp_ver: kani::any(),
        manufacturer: kani::any(),
        lmp_subver: kani::any(),
    };
    if v.manufacturer != 10 || v.hci_rev != v.lmp_subver {
        assert!(csr_is_fake(&v, kani::any()));
    }
}

/// The CSR clone test's findings, applied over any configured quirk set:
/// a clone gains every workaround and loses the 1.1-era quirks; a real
/// CSR chip keeps the table's quirks unchanged.
#[kani::proof]
fn csr_detected_applies() {
    let q = Quirks(kani::any());
    let fake = csr_detected(true).apply(q);
    assert!(fake.contains(CSR_CLONE_SET) && !fake.intersects(CSR_CLONE_CLEAR));
    assert!(fake.contains(q.without(CSR_CLONE_CLEAR)));
    assert_eq!(csr_detected(false).apply(q), q);
}
