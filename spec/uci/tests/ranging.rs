//! Ranging widths, tail validation and variable DL-TDoA records.
use uci::{
    Error, Id, Kind, Message, Notice,
    ranging::{Address, Format, Report, Value},
};
fn header(kind: u8, wide: bool, count: u8) -> Vec<u8> {
    let mut b = vec![0; 25];
    b[0] = 8;
    b[4] = 7;
    b[8] = 2;
    b[9] = 23;
    b[13] = kind;
    b[15] = u8::from(wide);
    b[16] = 9;
    b[24] = count;
    b
}

#[test]
fn two_way_and_vendor_bytes() {
    for wide in [false, true] {
        let mut bytes = header(1, wide, 2);
        let mut record = [0; 31];
        record[..2].copy_from_slice(&[22, 1]);
        let offset = if wide { 8 } else { 2 };
        record[offset + 2..offset + 7].copy_from_slice(&[9, 7, 254, 255, 74]);
        record[offset + 17] = 87;
        bytes.extend(record);
        bytes.extend(record);
        for n in 0..bytes.len() {
            assert!(Report::parse(&bytes[..n]).is_err(), "{n}");
        }
        bytes.extend([0xde, 0xad]);
        let msg = Message {
            id: Id {
                kind: Kind::Notification,
                group: 2,
                opcode: 0,
            },
            payload: &bytes,
        };
        let Notice::Ranging(r) = Notice::parse(msg).unwrap() else {
            panic!()
        };
        assert_eq!(r.vendor, [0xde, 0xad]);
        assert_eq!(r.format(), Format::TwoWay);
        assert_eq!((r.sequence, r.token, r.interval, r.primary), (8, 7, 23, 9));
        assert_eq!(r.measurements().len(), 2);
        for m in r.measurements() {
            assert_eq!(
                m.address,
                if wide {
                    Address::Extended(278)
                } else {
                    Address::Short(278)
                }
            );
            let Value::TwoWay(v) = m.value else { panic!() };
            assert_eq!(v.distance, 0x709);
            assert_eq!(v.local.azimuth.value, -2);
            assert_eq!(v.local.azimuth.fom, 74);
            assert_eq!(v.rssi, 87);
        }
    }
}
#[test]
fn one_way_angles() {
    let mut b = header(3, true, 1);
    b.extend([7, 6, 5, 4, 3, 2, 1, 0, 0, 1, 21, 2, 0, 1, 2, 3, 4, 5, 6]);
    let r = Report::parse(&b).unwrap();
    let m = r.measurements().next().unwrap();
    assert_eq!(m.nlos, 1);
    let Value::Aoa(v) = m.value else { panic!() };
    assert_eq!(v.sequence, 21);
    assert_eq!(v.block, 2);
    assert_eq!(v.local.elevation.fom, 6);
}
#[test]
fn downlink_timestamps_locations_and_rounds() {
    for loc in 0..3u16 {
        for mask in [0, 2, 8, 10] {
            let mut b = header(2, false, 1);
            b.extend([5, 6, 0, 4]);
            b.extend((mask | loc << 5 | 2 << 7).to_le_bytes());
            b.extend([1, 0, 3, 4, 5, 0, 6, 7, 0, 8, 9]);
            let tx = if mask & 2 == 0 { 5 } else { 8 };
            let rx = if mask & 8 == 0 { 5 } else { 8 };
            b.extend(&0x6655_4433_2211_u64.to_le_bytes()[..tx]);
            b.extend(&0x8899_aabb_ccdd_u64.to_le_bytes()[..rx]);
            b.extend([0; 14]);
            let n = [0, 12, 10][loc as usize];
            b.extend(&[42; 12][..n]);
            b.extend([9, 18]);
            for k in 25..b.len() {
                assert!(Report::parse(&b[..k]).is_err());
            }
            let r = Report::parse(&b).unwrap();
            let Value::DlTdoa(m) = r.measurements().next().unwrap().value else {
                panic!()
            };
            assert_eq!(
                m.tx,
                if tx == 8 {
                    0x6655_4433_2211
                } else {
                    0x55_4433_2211
                }
            );
            assert_eq!(
                m.rx,
                if rx == 8 {
                    0x8899_aabb_ccdd
                } else {
                    0x99_aabb_ccdd
                }
            );
            assert_eq!(m.location.len(), n);
            assert_eq!(m.rounds, [9, 18]);
        }
    }
    let mut b = header(2, false, 1);
    b.extend([0, 0, 0, 1, 96, 0, 0, 0, 0, 0]);
    assert_eq!(Report::parse(&b), Err(Error::Field));
}
