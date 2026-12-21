//! Packet multiplexing, marker errors and uniform image transmission.
use csi2::{
    DataType, Lanes, PacketId, Phy, Raw,
    frame::{Error, Event, Frame, Layout, Tracker},
    wire::{self, Header, Packet},
};
use proptest::prelude::*;
fn dphy() -> Lanes {
    Lanes::new(Phy::Dphy, &[3, 0, 1, 2]).unwrap()
}
fn primary() -> PacketId {
    PacketId::new(9, Raw::Bits12.dt()).unwrap()
}
fn short(id: PacketId, value: u16) -> [u8; 4] {
    Header::new(id, value).dphy().unwrap()
}
fn long(id: PacketId, data: &[u8]) -> Vec<u8> {
    let mut out = vec![0; dphy().packet_bytes(Some(data.len() as u16))];
    Packet::write(dphy(), id, data, &mut out).unwrap();
    out
}
#[test]
fn virtual_channels_share_the_link() {
    let id = primary();
    let other = PacketId::new(1, id.dt()).unwrap();
    assert_eq!(other.di(), id.di());
    let first = long(id, &[1, 2, 3, 4, 5, 6]);
    let second = long(id, &[7, 8, 9, 10, 11, 12]);
    let metadata = long(id.with_type(DataType::EMBEDDED8), &[0x4c; 7]);
    let mut bytes = vec![];
    bytes.extend(short(other.with_type(DataType::FS), 400));
    bytes.extend(short(id.with_type(DataType::FS), 300));
    bytes.extend(metadata);
    bytes.extend(first);
    bytes.extend(long(other, &[81, 82, 83]));
    bytes.extend(second);
    bytes.extend(short(id.with_type(DataType::FE), 300));
    bytes.extend(short(other.with_type(DataType::FE), 400));
    let (frame, next) = Frame::read(dphy(), id, &bytes).unwrap();
    assert_eq!(next.len(), 4);
    let summary = frame.report();
    assert_eq!(
        (summary.rows, summary.width(), summary.number),
        (2, Some(4), 300)
    );
    assert_eq!(summary.stats.packets, 5);
    let mut image = [255; 13];
    assert_eq!(frame.copy(&mut image), Ok(12));
    assert_eq!(image, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 255]);
    let (partner, next) = Frame::read(dphy(), other, &bytes).unwrap();
    assert_eq!(next, []);
    assert_eq!(partner.report().number, 400);
    assert_eq!(partner.report().stats.packets, 3);
    assert_eq!(partner.rows().next(), Some([81, 82, 83].as_slice()));
}

#[test]
fn tracker_aborts_bad_boundaries_and_recovers() {
    let id = primary();
    let mut tracker = Tracker::new(id).unwrap();
    let marker = |dt, n| {
        Packet::read(dphy(), &short(id.with_type(dt), n))
            .unwrap()
            .0
            .header
    };
    let fs = marker(DataType::FS, 8);
    let fe = marker(DataType::FE, 8);
    let p = |header| Packet {
        header,
        payload: &[],
        checksum: None,
        repair: wire::Repair::None,
    };
    assert_eq!(tracker.push(p(fe)), Err(Error::MissingStart));
    for (headers, problem) in [
        (vec![fs, fs], Error::Nested),
        (vec![fs, fe], Error::Empty),
        (vec![fs, marker(DataType::FE, 9)], Error::FrameNumber),
        (
            vec![fs, marker(DataType::LS, 7), marker(DataType::LE, 8)],
            Error::LineNumber,
        ),
        (vec![fs, marker(DataType::LS, 7), fe], Error::LineNumber),
        (
            vec![fs, marker(DataType::LS, 7), marker(DataType::LS, 8)],
            Error::LineNumber,
        ),
    ] {
        let mut result = Ok(Event::Other);
        for h in headers {
            result = tracker.push(p(h));
        }
        assert_eq!(result, Err(problem));
        assert_eq!(tracker.active(), None);
    }
    let row = long(id, &[0; 6]);
    let data = Packet::read(dphy(), &row).unwrap().0;
    assert_eq!(tracker.push(data), Err(Error::MissingStart));
    assert_eq!(tracker.push(p(fs)), Ok(Event::Start(8)));
    assert_eq!(tracker.active(), Some(8));
    assert!(matches!(
        tracker.push(data),
        Ok(Event::Row { index: 0, .. })
    ));
    let next = long(id, &[0; 3]);
    assert_eq!(
        tracker.push(Packet::read(dphy(), &next).unwrap().0),
        Err(Error::WordCount)
    );
    assert_eq!(tracker.active(), None);
}

fn layout() -> Layout {
    Layout {
        lanes: dphy(),
        id: primary(),
        rows: 2,
        word_count: 6,
        markers: true,
    }
}
#[test]
fn strict_and_diagnostic_treatment_of_bad_payloads() {
    let l = layout();
    let mut bytes = [0; 48];
    assert_eq!(l.write(7, &[0x01; 12], &mut bytes), Ok(48));
    // FS, LS, image, LE, LS, image, LE, FE.
    bytes[3] ^= 1;
    bytes[8] ^= 64;
    bytes[33] ^= 1;
    let (f, next) = Frame::inspect(l.lanes, l.id, &bytes).unwrap();
    assert_eq!(next, []);
    let r = f.report();
    assert_eq!(r.stats.packets, 8);
    assert_eq!(r.stats.repaired, 2);
    assert_eq!(r.stats.damaged, 1);
    assert!(r.first.valid());
    let fault = r.stats.first_bad.unwrap();
    assert_eq!(
        Frame::read(l.lanes, l.id, &bytes),
        Err(Error::Wire(wire::Error::Payload(fault)))
    );
    assert_eq!(f.rows().nth(1), Some([1, 0, 1, 1, 1, 1].as_slice()));
    bytes[8] ^= 32;
    assert!(matches!(
        Frame::inspect(l.lanes, l.id, &bytes),
        Err(Error::Wire(wire::Error::Ecc(_)))
    ));
}

#[test]
fn frame_sizes_and_failures() {
    let l = layout();
    let mut dst = [42; 48];
    assert_eq!(l.write(10, &[0; 11], &mut dst), Err(Error::Length));
    assert_eq!(l.write(10, &[0; 12], &mut dst[..47]), Err(Error::Length));
    assert_eq!(dst, [42; 48]);
    l.write(10, &[0; 12], &mut dst).unwrap();
    assert_eq!(
        Frame::read(l.lanes, l.id, &dst[..44]),
        Err(Error::Incomplete)
    );
    let short_id = l.id.with_type(DataType::LS);
    assert!(matches!(Tracker::new(short_id), Err(Error::DataType)));
    assert_eq!(
        Layout { id: short_id, ..l }.encoded_bytes(),
        Err(Error::DataType)
    );
    assert_eq!(Layout { rows: 0, ..l }.encoded_bytes(), Err(Error::Length));
    let (frame, _) = Frame::read(l.lanes, l.id, &dst).unwrap();
    let mut short = [75; 11];
    assert_eq!(frame.copy(&mut short), Err(Error::Length));
    assert_eq!(short, [75; 11]);
}

#[test]
fn independent_cphy_header_recovery_on_each_line() {
    let lanes = Lanes::new(Phy::Cphy, &[0, 2]).unwrap();
    let l = Layout {
        lanes,
        id: PacketId::new(24, Raw::Bits10.dt()).unwrap(),
        rows: 3,
        word_count: 5,
        markers: false,
    };
    let mut data = vec![0; l.encoded_bytes().unwrap()];
    l.write(1, &[9; 15], &mut data).unwrap();
    data[0] ^= 8;
    data[24 + 4] ^= 16;
    data[24 + 32 + 20] ^= 128;
    data[24 + 32 * 3 + 14] ^= 1;
    let frame = Frame::read(lanes, l.id, &data).unwrap().0;
    assert_eq!(frame.report().stats.discarded, 4);
    assert_eq!(frame.report().width(), Some(4));
    assert_eq!(frame.rows().count(), 3);
}

proptest! {
    #[test]
    fn encoded_frame_reaches_all_rows(
        number in any::<u16>(),width in 1..15u16,rows in 1..9u16,markers in any::<bool>(),
        vc in 0..32u8,n in 0..4usize,seed in any::<u8>()
    ){
        let lanes=if n==0{dphy()}else{Lanes::new(Phy::Cphy,&[1,2,0][..n]).unwrap()};
        let id=PacketId::new(if n==0{vc&15}else{vc},Raw::Bits8.dt()).unwrap();
        let l=Layout{lanes,id,rows,markers,word_count:width};
        let payload:Vec<u8>=(0..l.payload_bytes()).map(|i| (i as u8).wrapping_add(seed)).collect();
        let mut wire=vec![0x8e;l.encoded_bytes().unwrap()+3];
        l.write(number,&payload,&mut wire).unwrap();
        let (view,rest)=Frame::read(lanes,id,&wire).unwrap();
        prop_assert_eq!(rest,[0x8e;3]);
        let report=view.report();
        prop_assert_eq!(report.number,number);
        prop_assert_eq!((report.width(),report.rows),(Some(u32::from(width)),rows));
        let mut decoded=vec![0;l.payload_bytes()];
        view.copy(&mut decoded).unwrap();
        prop_assert_eq!(decoded,payload);
    }

    #[test]
    fn frame_length_checked_against_u64(
        rows in 1..=u16::MAX,wc in 1..=u16::MAX,markers in any::<bool>(),n in 1..=3usize
    ){
        let lanes=Lanes::new(Phy::Cphy,&[0,1,2][..n]).unwrap();
        let l=Layout{lanes,id:primary(),rows,word_count:wc,markers};
        let n=n as u64;
        let header=12*n;
        let body=(u64::from(wc)+2).div_ceil(n*2)*(n*2);
        let unit=if markers{header*3+body}else{header+body};
        let total=header*2+u64::from(rows)*unit;
        prop_assert_eq!(l.encoded_bytes().ok(),usize::try_from(total).ok());
    }
}
