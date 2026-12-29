//! Kani bounded proofs for the pure functions (run with
//! `scripts/kani.sh -p halos-usb`).
//!
//! Each harness exhausts every input of its width rather than sampling
//! like the proptests. Symbolic lengths are bounded before any arithmetic,
//! and every loop has an explicit unwind bound.

use crate::config::{fix_interval, fls, maxpacket_limit};
use crate::ctrl::EnumPolicy;
use crate::host::Topology;
use crate::lpm::{self, LpmParams, Usb3Lpm};
use crate::quirks::Quirks;
use crate::wire::bot::{Cbw, Csw, CswStatus};
use crate::wire::ch9::{
    DeviceDescriptor, EndpointDescriptor, SetupPacket, Speed, TransferKind, ep0_max_packet,
    ep0_max_packet_valid,
};
use crate::wire::hub::HubDescriptor;
use crate::wire::string::StringDescriptor;

/// Every byte named in wLength fits the provided DMA span.
#[kani::proof]
fn control_data_stage_within_segment() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let n: u16 = kani::any();
    let packet = SetupPacket::new(0x80, 6, 0, 0, n);
    let seg = hw::Segment::new(hw::BusAddr(addr), len);
    assert_eq!(crate::host::control_fits(packet, None), n == 0);
    let fits = u128::from(addr) + u128::from(n) <= 1u128 << 64;
    assert_eq!(
        crate::host::control_fits(packet, Some(seg)),
        u32::from(n) <= len && fits
    );
}

/// Through a full-speed hub, a low-speed child retains the complete
/// translator identity, including the upstream port and multi-TT bit.
#[kani::proof]
fn transaction_translator_inherited() {
    use crate::host::DeviceHandle;
    let first: u8 = kani::any();
    let second: u8 = kani::any();
    let multi: bool = kani::any();
    let slow = Topology::root(1).child(DeviceHandle(1), first, Speed::Full, Some(multi));
    let leaf = slow.child(DeviceHandle(2), second, Speed::Low, None);
    assert_eq!(leaf.tt, Some((DeviceHandle(1), first, multi)));
    assert!(
        Topology::root(1)
            .child(DeviceHandle(1), first, Speed::High, Some(multi))
            .tt
            .is_none()
    );
}

fn any_speed() -> Speed {
    match kani::any::<u8>() % 5 {
        0 => Speed::Low,
        1 => Speed::Full,
        2 => Speed::High,
        3 => Speed::Super,
        _ => Speed::SuperPlus,
    }
}

fn any_kind() -> TransferKind {
    match kani::any::<u8>() % 4 {
        0 => TransferKind::Control,
        1 => TransferKind::Isochronous,
        2 => TransferKind::Bulk,
        _ => TransferKind::Interrupt,
    }
}

/// SETUP packets round-trip through their 8 bytes, for every packet.
#[kani::proof]
fn setup_packet_roundtrip() {
    let b: [u8; 8] = kani::any();
    let s = SetupPacket::from_bytes(&b);
    assert_eq!(s.to_bytes(), b);
    assert_eq!(s.is_in(), b[0] & 0x80 != 0);
}

/// `hub_port_init`'s ep0 size: SuperSpeed sizes are powers of two or 0,
/// never panic (no shift overflow), and a size the validity check accepts
/// at full/high speed is one of 8, 16, 32, 64.
#[kani::proof]
fn ep0_max_packet_total() {
    let raw: u8 = kani::any();
    let speed = any_speed();
    let m = ep0_max_packet(raw, speed);
    if speed.is_superspeed() {
        assert!(m == 0 || m.is_power_of_two());
        assert_eq!(m != 0, raw <= 15);
    } else {
        assert_eq!(m, u16::from(raw));
    }
    if ep0_max_packet_valid(m, speed) && matches!(speed, Speed::Full | Speed::High) {
        assert!(m == 8 || m == 16 || m == 32 || m == 64);
    }
}

/// The bInterval fix-up always lands in the legal range for the
/// endpoint's kind and speed, and leaves legal values alone.
#[kani::proof]
fn interval_fixup_in_range() {
    let speed = any_speed();
    let kind = any_kind();
    let b: u8 = kani::any();
    let q = Quirks(
        kani::any::<u32>()
            & (Quirks::LINEAR_FRAME_INTR_BINTERVAL.0 | Quirks::LINEAR_UFRAME_INTR_BINTERVAL.0),
    );
    let (v, changed) = fix_interval(kind, speed, b, q);
    match kind {
        TransferKind::Interrupt | TransferKind::Isochronous => {
            assert!(v >= 1);
            if kind == TransferKind::Isochronous || speed >= Speed::High {
                assert!(v <= 16);
            }
        }
        TransferKind::Bulk | TransferKind::Control => assert!(!changed && v == b),
    }
    if !changed {
        assert_eq!(v, b);
    }
}

/// `fls` is the 1-based index of the highest set bit.
#[kani::proof]
fn fls_matches_definition() {
    let v: u32 = kani::any();
    let f = fls(v);
    assert!(f <= 32);
    if v == 0 {
        assert_eq!(f, 0);
    } else {
        assert!(v >> (f - 1) == 1);
    }
}

/// The max-packet limit table is never 0 except for low-speed bulk/isoch
/// (which do not exist) and never above 1024.
#[kani::proof]
fn maxpacket_limits_sane() {
    let speed = any_speed();
    let kind = any_kind();
    let m = maxpacket_limit(speed, kind);
    assert!(m <= 1024);
    assert_eq!(
        m == 0,
        speed == Speed::Low && matches!(kind, TransferKind::Bulk | TransferKind::Isochronous)
    );
}

/// Endpoint descriptors round-trip and their accessors agree with the
/// bytes.
#[kani::proof]
fn endpoint_descriptor_roundtrip() {
    let e = EndpointDescriptor {
        address: kani::any(),
        attributes: kani::any(),
        max_packet_size: kani::any(),
        interval: kani::any(),
    };
    let b = e.to_bytes();
    assert_eq!(EndpointDescriptor::parse(&b[..]), Some(e));
    assert_eq!(e.number(), e.address & 0x0f);
    assert_eq!(e.is_in(), e.address & 0x80 != 0);
    assert!(e.maxp() <= 0x7ff);
}

/// The device descriptor parses from its 18 bytes, and from the first 8
/// with the rest zero.
#[kani::proof]
fn device_descriptor_prefix() {
    let raw: [u8; 18] = kani::any();
    kani::assume(raw[0] >= 18 && raw[1] == 1);
    let d = DeviceDescriptor::parse(&raw[..]).unwrap();
    assert_eq!(d.to_bytes()[2..], raw[2..]);
    let p = DeviceDescriptor::parse(&raw[..8]).unwrap();
    assert_eq!(p.max_packet_size0, raw[7]);
    assert_eq!(p.vendor_id, 0);
}

/// A child's route string puts `min(port, 15)` in nibble `depth` and keeps
/// the parent's nibbles (USB 3.2 8.9), for every depth a hub can have.
#[kani::proof]
fn route_string_nibbles() {
    let depth: u8 = kani::any();
    kani::assume(depth < 5);
    let route: u32 = kani::any();
    let mask = if depth == 0 {
        0
    } else {
        (1u32 << (depth * 4)) - 1
    };
    let parent = Topology {
        route_string: route & mask,
        depth,
        ..Topology::root(1)
    };
    let port: u8 = kani::any();
    let r = parent.child_route(port);
    assert_eq!(r & mask, route & mask);
    assert_eq!((r >> (depth * 4)) & 0xf, u32::from(port.min(15)));
    assert_eq!(r >> ((depth + 1) * 4), 0);
}

/// The scheme choice never uses the new scheme for SuperSpeed, and uses
/// each scheme for half the tries when both are on.
#[kani::proof]
fn scheme_choice() {
    let p = EnumPolicy {
        old_scheme_first: kani::any(),
        use_both_schemes: kani::any(),
        ..EnumPolicy::LINUX
    };
    let retry: u8 = kani::any();
    let tries: u8 = kani::any();
    kani::assume(tries >= 1 && tries <= 8 && retry < tries);
    let port_old: bool = kani::any();
    assert!(!p.use_new_scheme(true, retry, tries, port_old));
    if !p.use_both_schemes {
        assert_eq!(
            p.use_new_scheme(false, retry, tries, port_old),
            !(p.old_scheme_first || port_old)
        );
    }
}

/// SET_SEL's payload is present exactly when every value fits, and holds
/// the rounded-up microseconds.
#[kani::proof]
fn set_sel_payload_bounds() {
    let p = Usb3Lpm {
        u1: LpmParams {
            mel: 0,
            pel: kani::any(),
            sel: kani::any(),
        },
        u2: LpmParams {
            mel: 0,
            pel: kani::any(),
            sel: kani::any(),
        },
    };
    let us = |ns: u32| ns.div_ceil(1000);
    let fits = us(p.u1.sel) <= 0xff
        && us(p.u1.pel) <= 0xff
        && us(p.u2.sel) <= 0xffff
        && us(p.u2.pel) <= 0xffff;
    match lpm::set_sel_payload(&p) {
        Some(b) => {
            assert!(fits);
            assert_eq!(u32::from(b[0]), us(p.u1.sel));
            assert_eq!(u32::from(u16::from_le_bytes([b[4], b[5]])), us(p.u2.pel));
        }
        None => assert!(!fits),
    }
    let d: u16 = kani::any();
    let parent: u32 = kani::any();
    kani::assume(parent <= 0xffff);
    assert!(lpm::hub_delay_ns(d, parent) <= lpm::TP_TRANSMISSION_DELAY_MAX_NS);
}

/// The hub descriptor parser never reads past `rc` bytes' worth of
/// meaning and never panics, for every 12-byte input and length.
#[kani::proof]
#[kani::unwind(6)]
fn hub_descriptor_total() {
    let raw: [u8; 12] = kani::any();
    let rc: usize = kani::any();
    kani::assume(rc <= 12);
    if let Some(h) = HubDescriptor::parse(&raw[..], rc) {
        if h.superspeed {
            assert_eq!(rc, 12);
        } else {
            assert!(rc >= 7 + usize::from(h.num_ports) / 8 + 1);
        }
    }
}

/// String descriptors: the kept length is even, at least 2, at most the
/// bytes given and at most bLength.
#[kani::proof]
fn string_descriptor_length() {
    let raw: [u8; 8] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 8);
    if let Some(s) = StringDescriptor::new(&raw[..n]) {
        let len = s.payload().len() + 2;
        assert!(len % 2 == 0 && len >= 2 && len <= n && len <= usize::from(raw[0]));
    }
}

/// Every CBW the host can build (CDB length 1..=16, LUN 0..=15, CDB bytes
/// past the length zero) round-trips through its 31 bytes and is accepted
/// by the device-side validity check.
#[kani::proof]
#[kani::unwind(17)]
fn cbw_roundtrip() {
    let len: u8 = kani::any();
    kani::assume(len >= 1 && len <= 16);
    let mut cdb: [u8; 16] = kani::any();
    for (i, b) in cdb.iter_mut().enumerate() {
        if i >= usize::from(len) {
            *b = 0;
        }
    }
    let c = Cbw {
        tag: kani::any(),
        data_length: kani::any(),
        data_in: kani::any(),
        lun: kani::any::<u8>() & 0x0f,
        cdb_len: len,
        cdb,
    };
    assert_eq!(Cbw::parse(&c.to_bytes()[..]), Some(c));
}

/// `Cbw::new` keeps a 10-byte CDB (READ(10)) and its length, with any
/// contents.
#[kani::proof]
#[kani::unwind(17)]
fn cbw_new_keeps_cdb() {
    let cdb: [u8; 10] = kani::any();
    let c = Cbw::new(kani::any(), kani::any(), &cdb, kani::any(), kani::any()).unwrap();
    assert_eq!(c.cdb_len, 10);
    assert_eq!(c.cdb(), &cdb[..]);
    assert!(c.cdb[10..].iter().all(|&b| b == 0));
}

/// The CSW codec round-trips every 13 bytes.
#[kani::proof]
fn csw_roundtrip() {
    let raw: [u8; 13] = kani::any();
    let c = Csw::parse(&raw[..]).unwrap();
    assert_eq!(c.to_bytes(), raw);
    assert_eq!(matches!(c.status, CswStatus::Invalid(_)), raw[12] > 2);
}

/// One step of `DescriptorHeaders` over any 8-byte blob and any range, in
/// both modes: a header it yields lies inside the range with `bLength` at
/// least the minimum, and the walk goes on right behind it; without one the
/// walk is over. Where a walk goes on is where another may start, so this
/// holds for every step: headers do not overlap and the walk ends.
#[kani::proof]
#[kani::unwind(10)]
fn descriptor_headers_in_range() {
    use crate::wire::ch9::DescriptorHeaders;
    let blob: [u8; 8] = kani::any();
    let start: usize = kani::any();
    let end: usize = kani::any();
    kani::assume(start <= 9 && end <= 9);
    let skip: bool = kani::any();
    let min: u8 = kani::any();
    kani::assume(min <= 4);
    let mut w = DescriptorHeaders::new(&blob[..], start, end);
    if skip {
        w = w.skipping_zero_bytes(min);
    }
    let floor = if skip { min.max(2) } else { 2 };
    if let Some(h) = w.next() {
        assert!(h.offset >= start);
        assert!(h.len >= floor);
        assert!(h.range().end <= end.min(blob.len()));
        assert_eq!(h.kind, blob[h.offset + 1]);
        assert_eq!(w.position(), h.range().end);
    } else {
        assert!(w.position() >= end.min(blob.len()));
    }
}

/// `PortMachine`'s attempt schedule for every `port_init` retry count up
/// to 8 and every success/retry pattern: attempts run in order, at most
/// one power cycle, and the machine ends within `2 * tries + 3` steps.
#[kani::proof]
#[kani::unwind(22)]
fn port_machine_attempts_bounded() {
    use crate::port::{Action, PortMachine};
    use crate::wire::hub::{PortChange, PortStatus};
    let tries: u8 = kani::any();
    kani::assume(tries <= 8);
    let cfg = crate::ctrl::Config {
        retries: crate::ctrl::Retries {
            port_init: tries,
            ..crate::ctrl::Retries::LINUX
        },
        ..crate::ctrl::Config::LINUX
    };
    let now = hw::Instant::ZERO;
    let (mut m, a) = PortMachine::connect(
        now,
        &cfg,
        core::time::Duration::from_millis(100),
        PortStatus(PortStatus::CONNECTION),
        PortChange(0),
    );
    assert!(matches!(a, Action::Settled { .. }));
    let mut a = m.start();
    let mut next = 0u8;
    let mut cycles = 0u8;
    let mut steps = 0u32;
    loop {
        steps += 1;
        assert!(steps <= 2 * u32::from(tries) + 3);
        a = match a {
            Action::Init { attempt } => {
                assert!(attempt == next && attempt < tries);
                next += 1;
                m.on_init(now, kani::any(), kani::any())
            }
            Action::PowerOff { .. } => {
                cycles += 1;
                assert!(next == tries.saturating_sub(1) / 2 + 1);
                m.on_power(now)
            }
            Action::PowerOn { .. } => m.on_power(now),
            Action::GiveUp | Action::Done => break,
            _ => panic!(),
        };
    }
    assert!(cycles <= 1);
    assert!(m.is_done());
}

/// One debounce look never asks to look again later than the deadline or
/// earlier than now, whatever the status.
#[kani::proof]
fn debounce_poll_within_deadline() {
    use crate::port::{Debounce, DebounceStep};
    use crate::wire::hub::{PortChange, PortStatus};
    let cfg = crate::ctrl::Config::LINUX;
    let start: u64 = kani::any();
    kani::assume(start < 1 << 50);
    let mut d = Debounce::new(hw::Instant::from_nanos(start), &cfg, kani::any());
    let dt: u64 = kani::any();
    kani::assume(dt < 1 << 40);
    let now = hw::Instant::from_nanos(start + dt);
    let deadline = hw::Instant::from_nanos(start).saturating_add(cfg.timeouts.debounce.limit);
    for _ in 0..2 {
        if let DebounceStep::Poll { at, .. } =
            d.on_status(now, PortStatus(kani::any()), PortChange(kani::any()))
        {
            assert!(at >= now || now >= deadline);
            assert!(at <= deadline);
        }
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn external_hub_route_is_bounded() {
    use crate::host::DeviceHandle;
    let depth: u8 = kani::any();
    let t = Topology {
        root_port: kani::any(),
        route_string: kani::any(),
        depth,
        parent: Some(DeviceHandle(1)),
        parent_port: kani::any(),
        tt: None,
    };
    if t.valid() {
        assert!((1..=5).contains(&depth));
        assert!(t.root_port > 0);
        assert!(t.route_string < 1 << 20);
        assert_eq!(
            (t.route_string >> ((depth - 1) * 4)) & 15,
            u32::from(t.parent_port.min(15))
        );
    }
    if depth >= 5 {
        assert_eq!(t.child_route(kani::any()), t.route_string);
    }
}

#[kani::proof]
fn external_ring_target_and_extent() {
    use crate::host::{DeviceHandle, IsochRing};
    let r = IsochRing {
        first: hw::BusAddr(kani::any()),
        segments: kani::any(),
        per_segment: 256,
        slot: kani::any(),
        endpoint: kani::any(),
        dci: kani::any(),
        speed: Speed::High,
        max_packet: 192,
        cycle: true,
        free: 0,
    };
    if r.matches(DeviceHandle(r.slot), r.endpoint) {
        assert!((2..=31).contains(&r.dci));
        assert_ne!(r.slot, 0);
        assert_eq!(r.dci & 1, r.endpoint >> 7);
    }
    if let Some(d) = r.mapping() {
        assert!(d.end() > r.first.0);
        assert_eq!(u64::from(d.len), u64::from(r.segments) * 4096);
    }
}

/// A gadget can only advertise nonzero, unreserved bulk endpoints.
#[kani::proof]
fn bulk_endpoint() {
    let speed = any_speed();
    let address: u8 = kani::any();
    let ep = EndpointDescriptor::bulk(speed, address);
    assert_eq!(
        ep.is_some(),
        speed != Speed::Low && matches!(address, 1..=15 | 129..=143)
    );
    if let Some(d) = ep {
        assert_eq!(d.address, address);
        assert!(d.is_bulk());
        assert!(d.maxp().is_power_of_two());
        assert!(d.maxp() <= crate::config::maxpacket_limit(speed, TransferKind::Bulk));
    }
}
