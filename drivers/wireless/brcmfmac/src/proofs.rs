//! Device-independent boundaries used before descriptor publication.
use crate::wire::{
    cis::Module,
    firmware::checked_length,
    ipc::addressable,
    message::{Cursor, Submission, kind},
    nci::{bank_bytes, banks},
    wl::channel,
};
use hw::{BusAddr, ByteSource, Segment};

/// One tuple, from anything the tuples before it can have left: a value
/// that was there stays, a new vendor is the tuple's 1 to 8 bytes, and less
/// is left to read. So however long the walk is, it ends, and a complete
/// module has a type and a vendor. 12 bytes hold the longest tuple that is
/// accepted for its content and one that is a byte too long.
#[kani::proof]
#[kani::unwind(14)]
fn module_record() {
    let before = Module::any();
    kani::assume(!before.is_complete());
    let bytes: [u8; 12] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    let raw = &bytes[..n];
    let mut m = before;
    let Ok(rest) = m.take_tuple(raw) else { return };
    assert!(rest.len() < raw.len());
    if m.is_complete() {
        assert!(m.board_type != 0 && !m.vendor().is_empty());
    }
    if before.board_type != 0 {
        assert_eq!(m.board_type, before.board_type);
    }
    if !before.vendor().is_empty() {
        assert_eq!(m.vendor(), before.vendor());
    } else if !m.vendor().is_empty() {
        assert_eq!(raw[..3], [0x80, m.vendor().len() as u8 + 1, 0x81]);
        assert_eq!(m.vendor(), &raw[3..raw.len() - rest.len()]);
    }
}

#[kani::proof]
fn complemented_length() {
    let n: u16 = kani::any();
    let value = checked_length(n);
    assert_eq!(value as u16, n);
    assert_eq!((value >> 16) as u16, !n);
}

#[kani::proof]
fn ram_bank_measurement_fits_a_dword() {
    let info: u32 = kani::any();
    let revision: u8 = kani::any();
    let (_, count) = banks(revision, info);
    let bytes = bank_bytes(kani::any());
    assert!(bytes >= 8192 && bytes <= 1024 * 1024);
    assert!(u32::from(count) * bytes < 1 << 28);
}

#[kani::proof]
fn dma_range_within_mask() {
    let base: u64 = kani::any();
    let bytes: usize = kani::any();
    let bits: u8 = kani::any();
    if addressable(base, bytes, bits) {
        assert!(bits >= 1 && bits <= 64 && bytes != 0);
        let end = base + (bytes as u64 - 1);
        assert!(end >= base);
        if bits < 64 {
            assert!(end < 1u64 << bits);
        }
    }
}

#[kani::proof]
fn ring_wrap_and_epoch_are_independent() {
    let depth: u16 = kani::any();
    let index: u16 = kani::any();
    let epoch: u8 = kani::any();
    let phase = if kani::any() { 0x80 } else { 0 };
    kani::assume(index < depth && depth >= 2 && epoch < 253);
    let n = Cursor {
        index,
        epoch,
        phase,
    }
    .next(depth);
    assert!(n.index < depth);
    assert_eq!(n.index == 0, n.phase != phase);
    assert_eq!(n.epoch, (epoch + 1) % 253);
}

#[kani::proof]
#[kani::unwind(10)]
fn post_preserves_dma_fields() {
    let addr: u64 = kani::any();
    let len: u16 = kani::any();
    let id: u32 = kani::any();
    let msg = Submission::post(kind::RX, id, Segment::new(BusAddr(addr), len.into()));
    assert_eq!(msg.0.u32_at(4), id);
    assert_eq!(msg.0.u16_at(10), len);
    assert_eq!(msg.0.u64_at(24), addr);
}

#[kani::proof]
#[kani::unwind(10)]
fn chanspec_inversion() {
    let raw: u16 = kani::any();
    if let Ok(c) = channel::decode(raw) {
        assert!(channel::encode(c) == Ok(raw));
    }
}

#[kani::proof]
fn txpost_stride_covers_only_advertised_tags() {
    use crate::TxTags;
    let flags2: u32 = kani::any();
    let advertised: u32 = kani::any();
    let tags = TxTags::advertised(flags2, advertised);
    let length = tags.item_bytes();
    let mut required = 48usize;
    if tags.contains(TxTags::ART) {
        assert_ne!(flags2 & 0x40_0000, 0);
        assert_ne!(advertised & 8, 0);
        required += 30;
    }
    if tags.contains(TxTags::CHECKSUM) {
        assert_eq!(flags2 & 0x60_0000, 0x60_0000);
        required += 4;
    }
    assert!(length >= required && length - required < 8);
    assert!(length <= 88 && length % 8 == 0);
}

#[kani::proof]
fn radio_and_checksum_flags_do_not_alias() {
    use crate::wire::post::Receive;
    let bits: u16 = kani::any();
    match Receive::decode(bits) {
        Receive::Ethernet { checked } => {
            assert_eq!(bits & 2, 0);
            assert_eq!(checked, bits & 0x800 != 0);
        }
        Receive::Radio(part) => {
            assert_ne!(bits & 2, 0);
            assert_eq!(part as u16, (bits >> 8) & 3);
        }
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn rom_reports_preserve_nonterminal_status() {
    let status: i32 = kani::any();
    let mut bytes = [0; crate::wire::firmware::STATUS_LEN as usize];
    bytes[..4].copy_from_slice(&status.to_le_bytes());
    let report = crate::wire::firmware::Verification::decode(&bytes);
    assert_eq!(report.status, status);
    assert_eq!(
        report.rejected(),
        status > -5119 && status < -4096 && status != -4102
    );
}

#[kani::proof]
fn only_complete_initialization_allows_ipc() {
    let word: u32 = kani::any();
    let result = crate::wire::ipc::initialization(word);
    assert_eq!(result.is_ok(), word as u16 == 0x0201);
    if word as u16 == 0x0301 {
        assert_eq!(result, Err(crate::Fault::Halt.into()));
    }
}

#[kani::proof]
#[kani::unwind(12)]
fn aggregate_geometry() {
    use crate::{
        AggregateLimits, Features,
        wire::{
            aggregate::{Batch, Header},
            message::Response,
        },
    };
    let flags: u8 = kani::any();
    let tx: u8 = kani::any();
    let rx: u8 = kani::any();
    let mut head = Response([0; 40]);
    head.0[0] = kani::any();
    head.0[1] = kani::any();
    let limits = AggregateLimits::advertised(Features::DMA_INDEX, flags, tx, rx);
    if let Ok(header) = Header::parse(limits, &head) {
        let count = header.count();
        assert_eq!(count, head.0[1]);
        assert_ne!(count, 0);
        if head.kind() == kind::TX_BATCH {
            assert!(count <= tx && tx <= 10);
            assert_eq!(header.extended(), count > 4);
        } else {
            assert_eq!(head.kind(), kind::RX_BATCH);
            assert!(count <= rx && rx <= 7);
            assert_eq!(header.extended(), count > 2);
        }
        let mut batch = Batch::new(header, &Response([0; 40]));
        for _ in 0..count {
            assert!(batch.take().is_some());
        }
        assert!(batch.empty() && batch.take().is_none());
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn paired_receive_ranges() {
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let n: u32 = kani::any();
    let m: u32 = kani::any();
    let input = [Segment::new(BusAddr(a), n), Segment::new(BusAddr(b), m)];
    if let Ok(raw) = crate::wire::aggregate::pair([1, 2], input) {
        assert_eq!(raw.0[0], kind::RX_PAIR);
        assert_eq!(u32::from(raw.0.u16_at(4)), n);
        assert_eq!(u32::from(raw.0.u16_at(6)), m);
        assert_eq!(raw.0.u64_at(16), a);
        assert_eq!(raw.0.u64_at(24), b);
        assert!(n != 0 && m != 0);
        let end0 = a + u64::from(n - 1);
        let end1 = b + u64::from(m - 1);
        assert!(end0 < b || end1 < a);
    }
}

#[kani::proof]
#[kani::unwind(7)]
fn station_link_addresses() {
    use crate::wire::wl::mlo::{Capabilities, LINKS, station_eht};
    use eth::MacAddr;
    let features: u32 = kani::any();
    let enable: bool = kani::any();
    let updated = station_eht(features, enable);
    assert_eq!(updated & !4, features & !4);
    assert_eq!(updated & 4 == 0, enable);

    let address = MacAddr(kani::any());
    let maximum: u8 = kani::any();
    let caps = Capabilities {
        maximum,
        str_links: 0,
        emlsr_links: 0,
        flags: 0,
    };
    let first: u8 = kani::any();
    let second: u8 = kani::any();
    if let Ok(cfg) = caps.configuration(address) {
        assert!(maximum != 0 && usize::from(maximum) <= LINKS);
        assert!(address.is_valid());
        if let Some(link) = cfg.link_address(first) {
            assert!(first < maximum && link.is_valid());
            if maximum == 1 {
                assert!(link == address);
            } else {
                assert!(link.is_local() && link != address);
            }
            assert_eq!(cfg.link_address(second) == Some(link), second == first);
        } else {
            assert!(first >= maximum);
        }
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn host_llc_prefix() {
    let ethertype: u16 = kani::any();
    let eth = eth::frame::Header {
        src: eth::MacAddr([0; 6]),
        dst: eth::MacAddr([1; 6]),
        ethertype,
    };
    let segment = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok(frame) = crate::HostFrame::new(eth, segment, None) {
        assert!(ethertype >= 0x600);
        assert!(segment.len > 22 && segment.len <= 65535);
        assert!(segment.end() > segment.addr.0);
        let prefix = frame.prefix();
        assert_eq!(
            u16::from_be_bytes([prefix[12], prefix[13]]) as u32,
            segment.len - 14
        );
        assert_eq!(u16::from_be_bytes([prefix[20], prefix[21]]), ethertype);
        assert_eq!(prefix[19] == 248, matches!(ethertype, 0x80f3 | 0x8137));
    }
}

#[kani::proof]
#[kani::unwind(7)]
fn preferred_network_limits() {
    use crate::wire::wl::pfn::{Format, Network, Plan, Version};
    let networks = [Network {
        ssid: b"net",
        hidden: kani::any(),
        minimum: kani::any(),
    }];
    let plan = Plan {
        interval: kani::any(),
        repeat: kani::any(),
        exponent: kani::any(),
        networks: &networks,
        channels: &[],
        format: Format::Number,
    };
    let v = if kani::any() {
        Version::V2
    } else {
        Version::V3
    };
    let mut out = [0; 28];
    if let Ok(n) = plan.parameters(v, &mut out) {
        assert!(plan.interval > 0);
        assert!(plan.exponent <= 30);
        assert!(u64::from(plan.interval) << plan.exponent <= i32::MAX as u64);
        assert!(plan.exponent == 0 || plan.repeat != 0);
        assert_eq!(Version::parse(&out[..n]), Ok(v));
        assert_eq!(out.u32_at(4), plan.interval);
        assert_eq!(out[19], plan.exponent);
    }
}

#[kani::proof]
#[kani::unwind(7)]
fn scan_address_class_and_prefix() {
    use crate::wire::wl::scan::{Address, Scans};
    let keep: [u8; 6] = kani::any();
    let base = eth::MacAddr(kani::any());
    let scans = Scans(kani::any());
    let cfg = Address::from_keep_mask(base, keep, scans);
    if let Ok(out) = cfg.encode() {
        assert!(base.is_valid());
        assert_eq!(out[10] & 3, 0);
        assert_eq!(out.u16_at(16), scans.0);
        assert!(scans.0.trailing_zeros() < 4 && scans.0 < 64);
        for i in 0..6 {
            assert_eq!(out[4 + i], base.0[i]);
            assert_eq!(out[10 + i] & keep[i], 0);
            if keep[i] != 0 {
                assert_eq!(out[10 + i], 0);
            }
        }
    }
}

#[kani::proof]
fn filter_memory_is_disjoint() {
    use crate::wire::wl::apf::{Limits, Memory};
    let limits = Limits::new(1, 16).unwrap();
    let bytes: [u8; 24] = kani::any();
    if let Ok(view) = Memory::parse(limits, &bytes) {
        assert_eq!(bytes.u16_at(0), 1);
        assert_eq!(view.timestamp, bytes.u32_at(4));
        assert_eq!(view.program.len(), usize::from(bytes.u16_at(2)));
        assert!(!view.program.is_empty());
        assert_eq!(view.program.len() + view.data.len(), 16);
    }
}

#[kani::proof]
#[kani::unwind(17)]
fn nan_reason_selects_one_bit() {
    use crate::wire::wl::nan::Events;
    let reason: u32 = kani::any();
    let mut mask = Events::default();
    if mask.set(reason, true).is_ok() {
        assert!((1..=128).contains(&reason));
        assert!(mask.contains(reason));
        assert_eq!(u128::from_le_bytes(mask.0), 1u128 << (reason - 1));
        assert!(mask.set(reason, false).is_ok());
    } else {
        assert!(reason == 0 || reason > 128);
    }
    assert_eq!(u128::from_le_bytes(mask.0), 0);
}

#[kani::proof]
#[kani::unwind(8)]
fn nan_descriptor_fields_fit() {
    use crate::wire::wl::nan::Attribute;
    let bytes: [u8; 16] = kani::any();
    let attr = Attribute {
        id: 3,
        data: &bytes,
    };
    if let Ok(Some(desc)) = attr.descriptor() {
        assert_ne!(desc.control & 3, 3);
        let mut size = 9;
        if desc.binding.is_some() {
            size += 2;
        }
        let length = |field: Option<&[u8]>| field.map_or(0, |v| 1 + v.len());
        size += length(desc.matching) + length(desc.response) + length(desc.info);
        assert_eq!(size + desc.extension.len(), bytes.len());
    }
}

#[kani::proof]
#[kani::unwind(8)]
fn direct_interface_notification() {
    use crate::wire::wl::{
        event::{Event, Kind},
        p2p::Notice,
    };
    let data: [u8; 5] = kani::any();
    let e = Event {
        kind: Kind::IF,
        interface: kani::any(),
        bss: kani::any(),
        flags: 0,
        status: kani::any(),
        reason: 0,
        auth: 0,
        peer: eth::MacAddr([2, 1, 2, 3, 4, 5]),
        name: &[],
        data: &data,
    };
    if let Ok(Some(n)) = Notice::parse(e) {
        let c = n.change();
        assert_ne!(c.interface, 0);
        assert_ne!(c.bss, 0);
        assert!(e.bss == 0 || e.bss == c.bss);
        assert!(e.interface == 0 || e.interface == c.interface);
        assert_eq!(c.flags & 1, 0);
        assert_eq!(e.status, 0);
        assert!((1..=3).contains(&c.operation));
        assert!(matches!(c.role, 3 | 4));
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn direct_absence_schedule() {
    use crate::wire::wl::p2p::Absence;
    let offset: u32 = kani::any();
    let interval: u32 = kani::any();
    let duration: u32 = kani::any();
    let count: u8 = kani::any();
    let a = Absence::Requested {
        offset,
        interval,
        duration,
        count,
    };
    let mut out = [0; 20];
    let result = a.encode(&mut out);
    assert_eq!(
        result.is_ok(),
        count != 0 && count != 255 && duration != 0 && duration < interval
    );
    if result.is_ok() {
        assert_eq!(out.u32_at(4), offset);
        assert_eq!(out.u32_at(8), interval);
        assert_eq!(out.u32_at(12), duration);
        assert_eq!(out.u32_at(16), u32::from(count));
    }
}

#[kani::proof]
fn twt_midpoint() {
    use crate::wire::wl::twt::Range;
    let supported = Range {
        min: kani::any(),
        max: kani::any(),
    };
    let chosen = Range {
        min: kani::any(),
        max: kani::any(),
    };
    if let Ok(value) = supported.select(chosen) {
        assert!(supported.min <= chosen.min);
        assert!(supported.max >= chosen.max);
        assert!(chosen.min <= value && value <= chosen.max);
        assert!(value > 0 && value < u32::MAX);
        let twice = u64::from(value) * 2;
        let sum = u64::from(chosen.min) + u64::from(chosen.max);
        assert!(twice <= sum && sum - twice <= 1);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn twt_stats_bounds() {
    use crate::wire::wl::twt::{Id, Stats};
    let count: u32 = kani::any();
    let mut data = [0; 84];
    data[0] = 2;
    data[2] = 80;
    data[4..8].copy_from_slice(&count.to_le_bytes());
    data[8] = 2;
    data[10] = 72;
    data[20] = kani::any();
    data[21] = kani::any();
    let id = Id::new(3).unwrap();
    if let Ok(mut peers) = Stats::parse(&data, id) {
        assert_eq!(count, 1);
        assert_eq!(peers.len(), 1);
        let peer = peers.next().unwrap();
        assert_eq!(peer.session.raw(), 3);
        assert!(peer.link.is_none_or(|idx| idx < 16));
        assert!(peers.next().is_none());
    }
}

#[kani::proof]
fn beacon_skip_stays_positive_and_bounded() {
    use crate::wire::wl::signal::{Interval, Timing, Wake};
    let timing = Timing {
        period: kani::any(),
        dtim: kani::any(),
    };
    let dtims: u32 = kani::any();
    let listen: u16 = kani::any();
    let max: u32 = kani::any();
    let extend: u32 = kani::any();
    let cfg = timing.sleep(
        Interval::Requested { dtims, listen },
        max,
        extend,
        Wake::Concurrent,
    );
    let valid = timing.period != 0
        && timing.dtim != 0
        && dtims != 0
        && listen != 0
        && max != 0
        && extend != 0;
    assert_eq!(cfg.is_ok(), valid);
    if let Ok(l) = cfg {
        assert!(l.dtims() > 0 && l.dtims() <= dtims);
        assert_eq!(l.every_beacon(), Some(false));
    }
}

#[kani::proof]
fn signed_signal_thresholds() {
    use crate::wire::wl::signal::Window;
    let w = Window {
        low: kani::any(),
        high: kani::any(),
    };
    let cfg = w.encode();
    assert_eq!(cfg.is_ok(), w.low < w.high);
    if let Ok(bytes) = cfg {
        assert_eq!(bytes[2].cast_signed(), w.high);
        assert_eq!(bytes[3].cast_signed(), w.low);
        assert_ne!(bytes, Window::STOP);
    }
}

#[kani::proof]
fn ftm_host_slot_and_buffers() {
    use crate::wire::wl::ftm::{Api, Config};
    let slot: u8 = kani::any();
    let frames: u8 = kani::any();
    let config = Config {
        api: Api::V4,
        slot,
        frames,
        peer: eth::MacAddr([2, 0, 0, 0, 0, 1]),
    };
    assert_eq!(config.id() & 0xff00, 0x7c00);
    assert_eq!(config.id() as u8, slot);
    if config.check().is_ok() {
        assert!((2..=31).contains(&frames));
        assert!(config.event_bytes() <= 1868);
        let space = u32::from(config.event_bytes()) - 12 - 4 - 16;
        let count = u32::from(frames);
        assert!(space >= 84 + count * 44);
        assert!(space >= 44 + (count + 1) * 56);
    } else {
        assert!(!(2..=31).contains(&frames));
    }
}

/// 802.11 time units and SI prefixes in picoseconds. Cover every
/// count and code, including unknown units and maximum seconds.
#[kani::proof]
fn ftm_interval_units() {
    use crate::wire::wl::ftm::Interval;
    let value: u32 = kani::any();
    let unit: u16 = kani::any();
    const NS: u128 = 1_000;
    const US: u128 = 1_000 * NS;
    const MS: u128 = 1_000 * US;
    const S: u128 = 1_000 * MS;
    let expected = match unit {
        0 => Some(1024 * US),
        1 => Some(S),
        2 => Some(MS),
        3 => Some(US),
        4 => Some(NS),
        5 => Some(1),
        _ => None,
    };
    assert_eq!(
        Interval::decode(1, unit).map(Interval::picoseconds),
        expected
    );
    let interval = Interval::decode(value, unit);
    assert_eq!(interval.is_some(), unit <= 5);
    if let Some(t) = interval {
        assert_eq!(t.picoseconds() >> 72, 0);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn wlc_version_fields() {
    use crate::device::station::WlcVersion;
    let bytes: [u8; 16] = kani::any();
    let v = WlcVersion::parse(&bytes);
    assert_eq!(
        v.is_ok(),
        bytes.u16_at(0) == 1 && bytes.u16_at(2) == 16 && bytes.u16_at(12) != 0
    );
    if let Ok(version) = v {
        for i in 0..4 {
            assert_eq!(version.epi[i], bytes.u16_at(4 + 2 * i));
        }
        assert_eq!(version.major, bytes.u16_at(12));
        assert_eq!(version.minor, bytes.u16_at(14));
    }
}

#[kani::proof]
fn direct_action_size() {
    use crate::wire::wl::p2p::action::{Format, V1_BYTES, V2_BYTES};
    let major: u16 = kani::any();
    let revision: Option<u16> = kani::any();
    let n: usize = kani::any();
    let layout = Format::new(major, revision);
    assert_eq!(
        layout.is_ok(),
        major != 0 && matches!(revision, None | Some(2))
    );
    if let Ok(format) = layout {
        let size = format.extent(n);
        assert_eq!(size.is_some(), n > 0 && n <= 1800);
        if let Some(total) = size {
            assert!(total + 20 <= crate::device::station::MAX_REQUEST);
            if revision.is_some() {
                assert_eq!(total, 52 + n);
                if n <= 192 {
                    assert!(total <= V2_BYTES);
                }
            } else {
                assert_eq!(total, V1_BYTES);
                assert!(28 + n <= total);
            }
        }
    }
}
