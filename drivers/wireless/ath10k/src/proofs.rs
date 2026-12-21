//! Descriptor boundaries and wire invariants.
use crate::{
    ce::{Descriptor, valid_range},
    target::{Engine, HOST},
};
use hw::{BusAddr, Segment};

#[kani::proof]
fn ce_range() {
    let addr: u64 = kani::any();
    let len: usize = kani::any();
    let end = u128::from(addr) + len as u128;
    assert_eq!(valid_range(BusAddr(addr), len), len > 0 && end <= 1 << 35);
}

#[kani::proof]
#[kani::unwind(17)]
fn ce_round_trip() {
    let addr = BusAddr(kani::any());
    let len: u32 = kani::any();
    let metadata: u16 = kani::any();
    let result = Descriptor::source(Segment::new(addr, len), metadata, kani::any());
    let valid = metadata < 4096 && len <= 65535 && valid_range(addr, len as usize);
    assert_eq!(result.is_ok(), valid);
    if let Ok(mut d) = result {
        d.hash = kani::any();
        let bytes = d.encode();
        assert_eq!(Descriptor::decode(&bytes, 0), Some(d));
    }
}

#[kani::proof]
fn host_mapping() {
    let id: u8 = kani::any();
    let engine = Engine::from_id(id);
    assert_eq!(engine.is_some(), matches!(id,0..=4|9..=11));
    if let Some(engine) = engine {
        assert!(engine.index() < HOST);
        assert_eq!(Engine::ALL[engine.index()], engine);
        assert_eq!(engine as u8, id);
        assert_eq!(engine.bit(), 1u16 << id);
    }
}

#[kani::proof]
fn steering_and_receive_geometry() {
    use crate::{
        Profile,
        htt::{Layout, Reorder},
    };
    let max_msdus: u8 = kani::any();
    let steering = kani::any();
    let extended = kani::any();
    let profile = Profile::Adrastea {
        steering,
        max_msdus,
        extended,
    };
    let host: bool = kani::any();
    let layout = Layout {
        entries: 128,
        fill: kani::any(),
        reorder: if host {
            Reorder::Host
        } else {
            Reorder::Firmware
        },
    };
    let valid = (4..=32).contains(&max_msdus);
    assert_eq!(profile.rfs().is_ok(), valid);
    if let Ok(Some(b)) = profile.rfs() {
        assert_eq!(b, [15, u8::from(steering), max_msdus, 0]);
    }
    assert_eq!(profile.phy(), extended);
    assert_eq!(
        layout.valid_for(profile),
        valid && !(steering && host) && (1..128).contains(&layout.fill)
    );
    assert_eq!(
        layout.bytes_for(profile),
        1024 + 2112 * usize::from(layout.fill)
    );
    assert_eq!(profile.slot_bytes() - profile.payload_offset(), 1560);
}

#[kani::proof]
fn aggregate_limits() {
    let limits = crate::htt::Aggregation {
        ampdu: kani::any(),
        amsdu: kani::any(),
    };
    let valid = limits.ampdu > 0 && limits.ampdu <= 64 && limits.amsdu > 0 && limits.amsdu < 32;
    let command = limits.command();
    assert_eq!(command.is_ok(), valid);
    if let Ok(b) = command {
        assert_eq!(b, [5, limits.ampdu, limits.amsdu, 0]);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn transmit_prefix_and_length() {
    use crate::htt::{Encapsulation, Options, Packet};
    use hw::ByteSource;
    let address: u64 = kani::any();
    kani::assume(address <= 0x7_fffe_0000);
    let len: u16 = kani::any();
    kani::assume(len >= 14);
    let fragments = [Segment::new(
        BusAddr(address),
        u32::from(len).next_multiple_of(4),
    )];
    let packet = Packet {
        fragments: &fragments,
        len,
        vdev: 0,
        tid: 6,
        mode: Encapsulation::Ethernet,
        options: Options::NONE,
        checksum: kani::any(),
        frequency: None,
    };
    let submission = packet.encode(1, BusAddr(0x1000)).unwrap();
    assert_eq!(submission.command.u16_at(4), len);
    assert_eq!(submission.extension.u64_at(24) & 0xffff_ffff_ffff, address);
    assert_eq!(submission.extension.u16_at(30), len);
    assert!(submission.prefetch.len <= 52);
    assert_eq!(packet.prefetch_for(crate::Profile::ADRASTEA), len.min(64));
    let inclusive: bool = kani::any();
    let bytes: usize = kani::any();
    let encoded = crate::htc::wire_length(Engine::Transmit, bytes, inclusive);
    assert_eq!(encoded.is_ok(), (1..=248).contains(&bytes));
    if let Ok(n) = encoded {
        assert_eq!(usize::from(n), bytes + if inclusive { 8 } else { 0 });
    }
    assert_eq!(submission.prefetch.len % 4, 0);
    assert!(submission.prefetch.len <= fragments[0].len);
}

#[kani::proof]
#[kani::unwind(10)]
fn completions_are_contained() {
    use crate::htt::wire::Completions;
    let mut b: [u8; 16] = kani::any();
    b[0] = 7;
    let len: u8 = kani::any();
    kani::assume(len <= 16);
    if let Ok(events) = Completions::parse(&b[..len as usize]) {
        let mut count = 0u8;
        for c in events.records() {
            count += 1;
            assert_eq!(c.ack_rssi.is_some(), b[3] & 8 != 0);
        }
        assert_eq!(count, b[2]);
        assert!(4 + 2 * count <= len);
    }
}

#[kani::proof]
fn table_chunk_rounding() {
    use crate::wmi::init::chunk_bytes;
    let size: u32 = kani::any();
    let flags: u32 = kani::any();
    kani::assume(flags != 0);
    if flags == 8 {
        let count = kani::any();
        assert_eq!(chunk_bytes(size, flags, count), chunk_bytes(size, 0, count));
        return;
    }
    let n = match flags {
        1 | 9 => 5,
        2 | 4 | 10 | 12 => 34,
        _ => 0,
    };
    let total = ((u64::from(size) + 3) & !3) * n;
    let v = chunk_bytes(size, flags, kani::any());
    assert_eq!(v.is_some(), total != 0 && total <= u64::from(u32::MAX));
    if let Some(bytes) = v {
        assert_eq!(u64::from(bytes), total);
    }
}

#[kani::proof]
fn native_bitmap_is_ordered() {
    use crate::wmi::wake::native_offset;
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    kani::assume(a <= b);
    let x = native_offset(a);
    let y = native_offset(b);
    let span = u32::from(b - a);
    assert!(x <= y);
    assert!(y - x >= span);
    assert!(y - x <= span + 14);
    assert_eq!(x == y, a == b);
}

#[kani::proof]
#[kani::unwind(13)]
fn scan_identity() {
    use crate::wmi::{event::Scan, scan::Id};
    let id = Id {
        vdev: kani::any(),
        scan: kani::any(),
        owner: kani::any(),
    };
    let event = Scan {
        vdev: u32::from(id.vdev),
        owner: 0xa000 | u32::from(id.owner),
        scan: 0xa000 | u32::from(id.scan),
        event: 0,
        reason: 0,
        frequency: 0,
    };
    assert_eq!(
        event.matches(id),
        id.vdev < 4 && id.owner <= 0xfff && id.scan <= 0xfff
    );
    assert!(
        !Scan {
            owner: event.owner ^ 1,
            ..event
        }
        .matches(id)
    );
}
#[kani::proof]
fn wdi_ids_and_depths() {
    use crate::{htt, wdi};
    let mut data = htt::Config::LINUX;
    data.tx = kani::any();
    data.rx.fill = kani::any();
    let cfg = wdi::Config {
        tx_entries: kani::any(),
        ce_entries: kani::any(),
        partition: kani::any(),
        moderation: kani::any(),
    };
    if let Ok(layout) = cfg.layout(data) {
        assert!(layout.tx.is_power_of_two() && layout.tx <= 16384);
        assert!(layout.ce.is_power_of_two() && layout.ce <= 32768);
        assert!(layout.rx.is_power_of_two() && layout.rx == layout.returns * 2);
        assert!(layout.rx >= data.rx.fill as usize * 16);
        let buffers = layout.pool / wdi::SLOT;
        assert!(buffers == layout.tx / 8 - 1);
        assert!(cfg.partition >= data.tx);
        assert!(buffers + cfg.partition as usize <= 65535);
    }
}

#[kani::proof]
#[kani::unwind(17)]
fn wdi_quota_preserves_octets() {
    use crate::wdi::Request;
    use hw::ByteSource;
    let n: u64 = kani::any();
    let mut b = [0xff; 16];
    assert_eq!(Request::Quota(n).encode(&mut b), 16);
    assert_eq!(b.u32_at(0), 0x6_0009);
    assert_eq!(b.u32_at(4), u32::from(n != 0));
    assert_eq!(b.u64_at(8), n);
}

#[kani::proof]
#[kani::unwind(17)]
fn wdi_completion_schema() {
    use crate::wdi::Response;
    use hw::ByteSource;
    let b: [u8; 20] = kani::any();
    let n: u8 = kani::any();
    kani::assume(n <= 20);
    if let Ok(r) = Response::parse(&b[..usize::from(n)]) {
        assert_eq!(b[0], 0x14);
        assert_eq!(b.u16_at(2), r.opcode());
        assert_eq!(u16::from(n), b.u16_at(4) + 8);
        match r {
            Response::Ack(_) => assert!(n == 8 && r.opcode() < 4),
            Response::Quota(set, total) => {
                assert!(n == 20 && u8::from(set) == b[8] && total == b.u64_at(12))
            }
            Response::Reached(total) => assert!(n == 16 && total == b.u64_at(8)),
            _ => unreachable!(),
        }
    }
}
#[kani::proof]
fn wake_filters_select_the_exact_ie() {
    use crate::wmi::offload::Beacon;
    let id: u8 = kani::any();
    let extension: bool = kani::any();
    let mut b = Beacon::EMPTY;
    b.select(extension, id, true);
    let word = (id / 32) as usize;
    let expected = 1u32 << (id % 32);
    assert_eq!(b.elements[word], if extension { 0 } else { expected });
    assert_eq!(b.extensions[word], if extension { expected } else { 0 });
    b.select(extension, id, false);
    assert_eq!(b.elements[word], 0);
    assert_eq!(b.extensions[word], 0);
}

#[kani::proof]
#[kani::unwind(17)]
fn solicited_node_uses_low_24_bits() {
    use crate::wmi::offload::Neighbor;
    use core::net::Ipv6Addr;
    let addr: [u8; 16] = kani::any();
    let n = Neighbor::new(Ipv6Addr::from(addr));
    let group = n.solicitation.octets();
    assert_eq!(
        group,
        [
            255, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 255, addr[13], addr[14], addr[15]
        ]
    );
}

#[kani::proof]
fn stats_table_end() {
    let count: u32 = kani::any();
    let start: usize = kani::any();
    let words: u8 = kani::any();
    let limit: usize = kani::any();
    let r = crate::wmi::stats::array_end(start, count, usize::from(words), limit);
    let end = start as u128 + u128::from(count) * u128::from(words) * 4;
    assert_eq!(r.is_ok(), end <= limit as u128);
    if let Ok(n) = r {
        assert_eq!(n as u128, end);
    }
}

#[kani::proof]
fn sar_qualifiers() {
    use crate::wmi::regulatory::{Band, Limit, Modulation};
    let bits: u8 = kani::any();
    let chain: u8 = kani::any();
    let row = Limit {
        band: (bits & 1 != 0).then_some(if bits & 8 == 0 { Band::Low } else { Band::High }),
        chain: (bits & 2 != 0).then_some(chain),
        modulation: (bits & 4 != 0).then_some(if bits & 16 == 0 {
            Modulation::Cck
        } else {
            Modulation::Ofdm
        }),
        value: kani::any(),
    };
    let [band, antenna, rate, power, mask] = row.words();
    assert_eq!(mask, u32::from(bits & 7));
    assert_eq!(band, u32::from(bits & 9 == 9));
    assert_eq!(antenna, if bits & 2 != 0 { u32::from(chain) } else { 0 });
    assert_eq!(rate, u32::from(bits & 20 == 20));
    assert_eq!(power, u32::from(row.value));
}

#[kani::proof]
#[kani::unwind(8)]
fn signal_monitor_order() {
    use crate::wmi::roam::Monitor;
    let low: [i8; 3] = kani::any();
    let high: [i8; 2] = kani::any();
    let m = Monitor {
        token: kani::any(),
        low: &low,
        high: &high,
        hysteresis: kani::any(),
        interval: kani::any(),
        count: kani::any(),
    };
    let id: u32 = kani::any();
    let words = m.words(id);
    assert_eq!(
        words.is_ok(),
        low[2] < low[1] && low[1] < low[0] && low[0] < high[0] && high[0] < high[1]
    );
    if let Ok(w) = words {
        assert_eq!(w[0], id);
        assert_eq!(w[1], m.token);
        assert_eq!(w[2], 0x1f);
        assert_eq!(w[3].cast_signed(), i32::from(low[0]));
        assert_eq!(w[7].cast_signed(), i32::from(high[1]));
        assert_eq!(w[8], 0);
        assert_eq!(w[11], m.interval);
        assert_eq!(w[12], m.count);
    }
}
