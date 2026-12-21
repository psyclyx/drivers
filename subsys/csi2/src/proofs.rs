//! CSI-2 field, grouping and packing invariants.
use crate::{Bayer, DataType, Lanes, PacketId, Phy, Raw};

#[kani::proof]
fn header_round_trip() {
    let di: u8 = kani::any();
    let high: u8 = kani::any();
    let decoded = PacketId::decode(di, high);
    assert_eq!(decoded.is_some(), high <= 7);
    if let Some(id) = decoded {
        assert_eq!(id.di(), di);
        assert_eq!(id.extension(), high);
        assert!(id.dt().bits() <= 63 && id.vc() <= 31);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn unique_lane_assignments() {
    let order: [u8; 4] = kani::any();
    let count: usize = kani::any();
    kani::assume(count <= 4);
    let phy = if kani::any() { Phy::Cphy } else { Phy::Dphy };
    if let Some(map) = Lanes::new(phy, &order[..count]) {
        assert!(count > 0 && count <= usize::from(phy.limit()));
        assert_eq!(map.mask().count_ones(), count as u32);
        for i in 0..count {
            assert_eq!(map.physical(i as u8), Some(order[i]));
            assert!(order[i] < phy.limit());
        }
        assert!(map.physical(count as u8).is_none());
    }
}

#[kani::proof]
fn packed_rows_are_exact() {
    let dt = DataType::new(kani::any()).and_then(DataType::raw);
    if let Some(raw) = dt {
        assert_eq!(raw.dt().raw(), Some(raw));
        let n: u32 = kani::any();
        if let Some(bytes) = raw.row_bytes(n) {
            assert!(bytes > 0);
            assert_eq!(u64::from(bytes) * 8, u64::from(n) * u64::from(raw.bits()));
        }
    }
}

#[kani::proof]
fn bayer_phase_is_reversible() {
    let x: u32 = kani::any();
    let y: u32 = kani::any();
    let b = Bayer::Rggb.crop(kani::any(), kani::any());
    assert_eq!(b.crop(x, y).crop(x, y), b);
}

#[kani::proof]
#[kani::unwind(10)]
fn raw10_group_round_trip() {
    let samples: [u16; 4] = kani::any();
    let mut bytes = [0; 5];
    let r = Raw::Bits10.pack(&samples, &mut bytes);
    if r.is_ok() {
        let mut result = [0; 4];
        assert!(Raw::Bits10.unpack(&bytes, &mut result).is_ok());
        assert_eq!(samples, result);
    } else {
        assert_eq!(bytes, [0; 5]);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn frame_stripes_and_lengths() {
    check_stripes(&[0]);
    check_stripes(&[0, 1]);
    check_stripes(&[0, 1, 2]);
}
fn check_stripes(order: &[u8]) {
    let count = order.len();
    let lanes = Lanes::new(Phy::Cphy, order).unwrap();
    let wc: u16 = kani::any();
    let size = lanes.packet_bytes(Some(wc));
    let body = lanes.header_bytes() + usize::from(wc) + 2;
    assert!(size >= body && size < body + count * 2);
    assert!(size.is_multiple_of(count * 2));
    assert!(lanes.packet_bytes(None) == count * 12);
    let rows = 3;
    let markers: bool = kani::any();
    let layout = crate::frame::Layout {
        lanes,
        rows,
        markers,
        word_count: wc,
        id: PacketId::new(31, DataType::EMBEDDED8).unwrap(),
    };
    if let Ok(n) = layout.encoded_bytes() {
        assert!(wc != 0);
        assert!(n > layout.payload_bytes());
        assert!(n.is_multiple_of(count * 2));
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn dphy_extended_identifier() {
    use crate::wire::{Error, Header, Repair};
    let vc: u8 = kani::any();
    kani::assume(vc < 32);
    let dt = DataType::new(kani::any::<u8>() & 63).unwrap();
    let h = Header::new(PacketId::new(vc, dt).unwrap(), kani::any());
    if vc < 16 {
        let map = Lanes::new(Phy::Dphy, &[0]).unwrap();
        let bytes = h.dphy().unwrap();
        assert_eq!(Header::read(map, &bytes), Ok((h, Repair::None)));
    } else {
        assert_eq!(h.dphy(), Err(Error::Channel(vc)));
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn cphy_duplicated_header() {
    use crate::wire::{Header, Repair};
    let dt = DataType::new(kani::any::<u8>() & 63).unwrap();
    let id = PacketId::new(kani::any::<u8>() & 31, dt).unwrap();
    let h = Header::new(id, kani::any());
    let lanes = Lanes::new(Phy::Cphy, &[0]).unwrap();
    let mut bytes = [0; 12];
    assert_eq!(h.write(lanes, &mut bytes), Ok(12));
    assert_eq!(Header::read(lanes, &bytes), Ok((h, Repair::None)));
    bytes[0] ^= 8;
    assert_eq!(
        Header::read(lanes, &bytes),
        Ok((h, Repair::Cphy { discarded: 1 }))
    );
}

#[kani::proof]
#[kani::unwind(10)]
fn raw7_stream_round_trip() {
    let mut group: [u16; 8] = kani::any();
    for v in &mut group {
        *v &= 127;
    }
    let mut packed = [0; 7];
    Raw::Bits7.pack_wire(&group, &mut packed).unwrap();
    let mut samples = [0; 8];
    Raw::Bits7.unpack_wire(&packed, &mut samples).unwrap();
    for i in 0..8 {
        assert_eq!(group[i], samples[i]);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn wide_samples_round_trip() {
    check_wide(Raw::Bits20);
    check_wide(Raw::Bits24);
}
fn check_wide(raw: Raw) {
    let mut group: [u32; 2] = kani::any();
    for v in &mut group {
        *v &= (1 << raw.bits()) - 1;
    }
    let mut packed = [0; 6];
    let n = usize::from(raw.word_count(2).unwrap());
    raw.pack_wide(&group, &mut packed[..n]).unwrap();
    let mut samples = [0; 2];
    raw.unpack_wide(&packed[..n], &mut samples).unwrap();
    assert_eq!(group[0], samples[0]);
    assert_eq!(group[1], samples[1]);
}

#[kani::proof]
fn frame_numbers_and_release() {
    use crate::{
        frame::{Error, Event, Tracker},
        wire::{Checksum, Header, Packet, Repair},
    };
    let id = PacketId::new(kani::any::<u8>() & 31, DataType::EMBEDDED8).unwrap();
    let mut tracker = Tracker::new(id).unwrap();
    let start: u16 = kani::any();
    let end: u16 = kani::any();
    let short = |dt, value| Packet {
        header: Header::new(id.with_type(dt), value),
        repair: Repair::None,
        payload: &[],
        checksum: None,
    };
    let row = Packet {
        header: Header::new(id, 1),
        repair: Repair::None,
        payload: &[1],
        checksum: Some(Checksum {
            received: kani::any(),
            computed: kani::any(),
        }),
    };
    assert_eq!(
        tracker.push(short(DataType::FS, start)),
        Ok(Event::Start(start))
    );
    assert!(matches!(tracker.push(row), Ok(Event::Row { index: 0, .. })));
    let result = tracker.push(short(DataType::FE, end));
    if start == end {
        let Ok(Event::End(report)) = result else {
            panic!("missing frame end")
        };
        assert_eq!(report.number, start);
        assert_eq!(report.stats.packets, 3);
        assert_eq!(report.rows, 1);
        assert_eq!(report.first.valid(), report.stats.damaged == 0);
    } else {
        assert_eq!(result, Err(Error::FrameNumber));
    }
    assert_eq!(tracker.active(), None);
}

#[kani::proof]
fn multiplex_row_distribution() {
    let phase: u16 = kani::any();
    let rows: u16 = kani::any();
    let height: u16 = kani::any();
    kani::assume(phase < height && rows != 0 && rows <= height);
    let (next, emit) = crate::frame::multiplex::due(phase, rows, height);
    assert!(next < height);
    assert!(
        u32::from(next) + if emit { u32::from(height) } else { 0 }
            == u32::from(phase) + u32::from(rows)
    );
    if rows == height {
        assert!(emit && next == phase);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn multiplex_distinguishes_streams_from_channels() {
    use crate::frame::{Layout, Multiplex};
    let lanes = Lanes::new(Phy::Dphy, &[0, 1]).unwrap();
    let a = Layout {
        lanes,
        id: PacketId::new(kani::any::<u8>() & 15, Raw::Bits10.dt()).unwrap(),
        rows: 2,
        word_count: 5,
        markers: kani::any(),
    };
    let b = Layout {
        id: PacketId::new(
            kani::any::<u8>() & 15,
            if kani::any() {
                DataType::user(0).unwrap()
            } else {
                Raw::Bits10.dt()
            },
        )
        .unwrap(),
        markers: kani::any(),
        ..a
    };
    let same = a.id.vc() == b.id.vc();
    if let Ok(mux) = Multiplex::new([a, b]) {
        assert!(a.id != b.id);
        assert!(mux.channels().count_ones() == if same { 1 } else { 2 });
        let pair = if same { 2 * lanes.header_bytes() } else { 0 };
        assert!(
            mux.encoded_bytes() + pair == a.encoded_bytes().unwrap() + b.encoded_bytes().unwrap()
        );
    } else {
        assert!(a.id == b.id || same && a.markers && b.markers);
    }
}
