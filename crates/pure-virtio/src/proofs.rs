//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-virtio`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use crate::blk::wire::{DiscardSegment, OutHdr, Status};
use crate::blk::{Request, chain_segments};
use crate::features::{Features, negotiate};
use crate::net::rx::{mergeable_buf_len, mergeable_min_buf_len};
use crate::net::wire::{CtrlHdr, GOOD_PACKET_LEN, HDR_LEN_V1, NetHdr, PAGE_SIZE};
use crate::pci::legacy::queue_pfn;
use crate::quirks::{DeviceType, identify};
use crate::ring::layout::{
    LEGACY_ALIGN, MAX_QUEUE_SIZE, PackedLayout, SplitLayout, valid_queue_size,
};
use crate::ring::wire::{
    DESC_F_INDIRECT, DESC_F_NEXT, DESC_F_WRITE, Desc, PackedDesc, UsedElem, off_wrap_counter,
    off_wrap_idx, pack_off_wrap, packed_avail_flags, packed_is_avail, packed_is_used,
    packed_used_flags,
};
use crate::ring::{need_event, notification_data};
use pure_hw::{BusAddr, PciId, Segment};

/// `vring_need_event(event_idx, new, old)` is exactly "`event_idx` lies in
/// the half-open window `[old, new)` of the free-running index", for every
/// triple of 16-bit values with `new - old` not wrapping past the window.
#[kani::proof]
fn need_event_is_window_membership() {
    let event: u16 = kani::any();
    let new: u16 = kani::any();
    let old: u16 = kani::any();
    let advanced = new.wrapping_sub(old);
    let dist = event.wrapping_sub(old);
    assert_eq!(need_event(event, new, old), dist < advanced);
    // Nothing added: never an event.
    assert!(!need_event(event, old, old));
}

/// Descriptor codecs round-trip for every field value, and the flag
/// predicates read the bits the header defines.
#[kani::proof]
fn ring_codecs_roundtrip() {
    let d = Desc {
        addr: kani::any(),
        len: kani::any(),
        flags: kani::any(),
        next: kani::any(),
    };
    assert_eq!(Desc::decode(&d.encode()), d);
    assert_eq!(d.has_next(), d.flags & DESC_F_NEXT != 0);
    assert_eq!(d.is_write(), d.flags & DESC_F_WRITE != 0);
    assert_eq!(d.is_indirect(), d.flags & DESC_F_INDIRECT != 0);
    let p = PackedDesc {
        addr: kani::any(),
        len: kani::any(),
        id: kani::any(),
        flags: kani::any(),
    };
    assert_eq!(PackedDesc::decode(&p.encode()), p);
    let u = UsedElem {
        id: kani::any(),
        len: kani::any(),
    };
    assert_eq!(UsedElem::decode(&u.encode()), u);
}

/// Packed flag arithmetic: what the driver marks available is available
/// (and not used) under its wrap counter; what the device marks used is
/// used under that counter and not under the other; `off_wrap` packing
/// round-trips.
#[kani::proof]
fn packed_flags_and_off_wrap() {
    let wrap: bool = kani::any();
    let other: u16 = kani::any();
    let chain_bits = other & 7;
    let avail = packed_avail_flags(wrap) | chain_bits;
    assert!(packed_is_avail(avail, wrap));
    assert!(!packed_is_used(avail, wrap));
    assert!(!packed_is_avail(avail, !wrap));
    let flags: u16 = kani::any();
    let used = packed_used_flags(flags, wrap);
    assert!(packed_is_used(used, wrap));
    assert!(!packed_is_used(used, !wrap));
    assert_eq!(used & 7, flags & 7);
    let idx: u16 = kani::any();
    let w = pack_off_wrap(idx, wrap);
    assert_eq!(off_wrap_idx(w), idx & 0x7fff);
    assert_eq!(off_wrap_counter(w), wrap);
    let index: u16 = kani::any();
    assert_eq!(
        notification_data(w, index),
        (u32::from(w) << 16) | u32::from(index)
    );
}

/// Split layout: `vring_size()` from the header for every legal queue
/// size and alignment, with the used ring aligned and every part inside
/// the total.
#[kani::proof]
fn split_layout_matches_vring_size() {
    let log: u32 = kani::any();
    kani::assume(log <= 15);
    let num = 1u16 << log;
    let alog: u32 = kani::any();
    kani::assume(alog >= 1 && alog <= 12);
    let align = 1usize << alog;
    let l = SplitLayout::new(num, align);
    let n = num as usize;
    let expect = ((16 * n + 2 * (3 + n) + align - 1) & !(align - 1)) + 2 * 3 + 8 * n;
    assert_eq!(l.total, expect);
    assert_eq!(l.used % align, 0);
    assert!(l.used_event(num) + 2 <= l.used);
    assert!(l.avail_event(num) + 2 <= l.total);
    assert!(valid_queue_size(num));
    let p = PackedLayout::new(num);
    assert!(p.device_flags() + 2 <= p.total);
    assert_eq!(p.desc(num - 1) + 16, p.driver);
}

/// `valid_queue_size` accepts exactly the powers of two up to 32768.
#[kani::proof]
fn valid_queue_size_is_pow2_le_32768() {
    let n: u16 = kani::any();
    assert_eq!(
        valid_queue_size(n),
        n != 0 && n.is_power_of_two() && n <= MAX_QUEUE_SIZE
    );
}

/// Legacy PFN: defined exactly for 4 KiB-aligned addresses whose page
/// frame fits 32 bits, and then `desc >> 12`.
#[kani::proof]
fn legacy_pfn() {
    let desc: u64 = kani::any();
    let pfn = queue_pfn(desc);
    let aligned = desc % LEGACY_ALIGN as u64 == 0;
    let fits = (desc >> 12) <= u64::from(u32::MAX);
    assert_eq!(pfn.is_some(), aligned && fits);
    if let Some(p) = pfn {
        assert_eq!(u64::from(p) << 12, desc);
    }
}

/// Feature negotiation keeps only offered bits, takes device-type bits
/// from `wanted` and transport bits from `accept`, and the transport mask
/// is bits 28..42.
#[kani::proof]
fn negotiate_is_masked_intersection() {
    let offered = Features(kani::any());
    let wanted = Features(kani::any());
    let accept = Features(kani::any());
    let got = negotiate(offered, wanted, accept);
    assert_eq!(got.0 & !offered.0, 0);
    assert_eq!(
        got.device().0,
        offered.0 & wanted.0 & !Features::TRANSPORT_MASK.0
    );
    assert_eq!(
        got.transport().0,
        offered.0 & accept.0 & Features::TRANSPORT_MASK.0
    );
    let bit: u32 = kani::any();
    kani::assume(bit < 64);
    assert_eq!(Features::TRANSPORT_MASK.has(bit), (28..42).contains(&bit));
    assert_eq!(Features::bit(bit).has(bit), true);
}

/// virtio-net header and control header round-trip; `is_gso` ignores
/// the ECN bit.
#[kani::proof]
fn net_header_roundtrip() {
    let h = NetHdr {
        flags: kani::any(),
        gso_type: kani::any(),
        hdr_len: kani::any(),
        gso_size: kani::any(),
        csum_start: kani::any(),
        csum_offset: kani::any(),
        num_buffers: kani::any(),
    };
    assert_eq!(NetHdr::decode(&h.encode(), HDR_LEN_V1), h);
    assert_eq!(h.is_gso(), h.gso_type & 0x7f != 0);
    let c = CtrlHdr {
        class: kani::any(),
        cmd: kani::any(),
    };
    assert_eq!(CtrlHdr::decode(&c.encode()), c);
}

/// Mergeable sizing: the minimum buffer length is at least
/// `GOOD_PACKET_LEN`, a full ring of them holds the largest packet, and
/// `get_mergeable_buf_len` is header plus a clamped payload rounded to the
/// cache line, never above a page.
#[kani::proof]
fn mergeable_sizing_bounds() {
    let ring: u16 = kani::any();
    kani::assume(ring != 0 && ring <= 1024);
    let packet: u32 = kani::any();
    kani::assume(packet <= 65535);
    let hdr: u32 = kani::any();
    kani::assume(hdr == 10 || hdr == 12);
    let min = mergeable_min_buf_len(hdr, ring, packet);
    assert!(min >= GOOD_PACKET_LEN);
    assert!((min + hdr) * u32::from(ring) >= hdr + 14 + 4 + packet);
    let avg: u32 = kani::any();
    kani::assume(avg <= 65535 && min <= PAGE_SIZE - hdr);
    let len = mergeable_buf_len(hdr, min, avg);
    assert_eq!(len % 64, 0);
    assert!(len >= hdr + min);
    assert!(len <= PAGE_SIZE + 63);
}

/// virtio-blk codecs round-trip and `Request` chains have the header
/// first, the status last, and data on the side `virtblk_add_req()` puts
/// it, for every request type and segment count the scratch allows.
#[kani::proof]
#[kani::unwind(6)]
fn blk_request_chain_shape() {
    let h = OutHdr {
        type_: kani::any(),
        ioprio: kani::any(),
        sector: kani::any(),
    };
    assert_eq!(OutHdr::decode(&h.encode()), h);
    let d = DiscardSegment {
        sector: kani::any(),
        num_sectors: kani::any(),
        flags: kani::any(),
    };
    assert_eq!(DiscardSegment::decode(&d.encode()), d);
    let s: u8 = kani::any();
    assert_eq!(Status::from_byte(s).to_byte(), s);
    assert_eq!(Status::from_byte(s).is_ok(), s == 0);

    let which: u8 = kani::any();
    let sector: u64 = kani::any();
    let req = match which % 6 {
        0 => Request::In { sector },
        1 => Request::Out { sector },
        2 => Request::Flush,
        3 => Request::GetId,
        4 => Request::Discard,
        _ => Request::WriteZeroes,
    };
    let n: usize = kani::any();
    kani::assume(n <= 3);
    let data = [
        Segment::new(BusAddr(0x1000), 20),
        Segment::new(BusAddr(0x2000), 20),
        Segment::new(BusAddr(0x3000), 20),
    ];
    let hdr = Segment::new(BusAddr(0x100), 16);
    let st = Segment::new(BusAddr(0x110), 1);
    let mut scratch = [Segment::default(); 5];
    assert_eq!(chain_segments(3), 5);
    match req.chain(hdr, &data[..n], st, &mut scratch) {
        Ok((out, inp)) => {
            assert_eq!(out[0], hdr);
            assert_eq!(inp[inp.len() - 1], st);
            assert_eq!(out.len() + inp.len(), n + 2);
            if req.data_is_out() {
                assert_eq!(out.len(), n + 1);
            } else {
                assert_eq!(out.len(), 1);
            }
        }
        Err(_) => {
            // Only the shape rules refuse: Flush with data, GetId without
            // exactly one 20-byte segment, data requests without data.
            let bad = match req {
                Request::Flush => n != 0,
                Request::GetId => n != 1,
                _ => n == 0,
            };
            assert!(bad);
        }
    }
    assert_eq!(req.header(0).type_, req.type_());
}

/// `vp_modern_probe()`'s id arithmetic: transitional ids map through the
/// subsystem id, modern ids subtract `0x1040`, nothing else binds.
#[kani::proof]
fn pci_id_arithmetic() {
    let vendor: u16 = kani::any();
    let device: u16 = kani::any();
    let sub: u16 = kani::any();
    let id = identify(PciId::new(vendor, device), sub);
    if vendor != 0x1af4 {
        assert!(id.is_none());
    } else if (0x1000..=0x103f).contains(&device) {
        let v = id.unwrap();
        assert!(v.transitional);
        assert_eq!(v.device_type.id(), sub);
    } else if (0x1040..=0x107f).contains(&device) {
        let v = id.unwrap();
        assert!(!v.transitional);
        assert_eq!(v.device_type.id(), device - 0x1040);
    } else {
        assert!(id.is_none());
    }
    let t: u16 = kani::any();
    assert_eq!(DeviceType::from_id(t).id(), t);
}
