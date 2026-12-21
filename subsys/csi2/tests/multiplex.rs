//! Multiple exposures and side data on a common packet link.
use csi2::{
    DataType, Lanes, PacketId, Phy, Raw,
    frame::{Error, Frame, Layout, Multiplex},
    wire::Packet,
};
use proptest::prelude::*;

fn fixtures(lanes: Lanes) -> [Layout; 3] {
    let primary = Layout {
        lanes,
        id: PacketId::new(9, Raw::Bits10.dt()).unwrap(),
        rows: 4,
        word_count: 10,
        markers: true,
    };
    [
        primary,
        Layout {
            id: PacketId::new(5, Raw::Bits10.dt()).unwrap(),
            ..primary
        },
        Layout {
            id: primary.id.with_type(DataType::user(0).unwrap()),
            rows: 2,
            word_count: 5,
            markers: false,
            ..primary
        },
    ]
}

#[test]
fn two_channels_share_sideband_markers_and_preserve_payloads() {
    for lanes in [
        Lanes::new(Phy::Dphy, &[2, 1, 0]).unwrap(),
        Lanes::new(Phy::Cphy, &[2, 0, 1]).unwrap(),
    ] {
        let streams = fixtures(lanes);
        let [a, b, c] = streams.map(|s| s.id);
        let mux = Multiplex::new(streams).unwrap();
        assert_eq!(mux.channels(), (1 << 9) | (1 << 5));
        let expected = 8 * lanes.packet_bytes(Some(10))
            + 2 * lanes.packet_bytes(Some(5))
            + 20 * lanes.header_bytes();
        assert_eq!(mux.encoded_bytes(), expected);
        let data: [&[u8]; 3] = [&[0xaa; 40], &[0x55; 40], &[0xc0; 10]];
        let mut out = vec![0; expected + 1];
        assert_eq!(mux.write(11, data, &mut out), Ok(expected));
        assert_eq!(out[expected], 0);
        let mut rest = &out[..expected];
        let mut ids = vec![];
        let mut fs = vec![];
        let mut fe = vec![];
        while !rest.is_empty() {
            let (p, next) = Packet::read(lanes, rest).unwrap();
            rest = next;
            let id = p.header.id;
            match id.dt() {
                DataType::FS => fs.push(id.vc()),
                DataType::FE => fe.push(id.vc()),
                dt if !dt.short() => ids.push(id),
                _ => (),
            }
        }
        assert_eq!(fs, [9, 5]);
        assert_eq!(fe, [9, 5]);
        assert_eq!(ids, [a, b, a, b, c, a, b, a, b, c]);
        for (layout, expected) in streams.into_iter().zip(data) {
            let frame = Frame::read(lanes, layout.id, &out).unwrap().0;
            let report = frame.report();
            assert_eq!(report.number, 11);
            assert_eq!(
                (report.rows, report.word_count),
                (layout.rows, layout.word_count)
            );
            assert_eq!(report.stats.packets, if layout.id == b { 14 } else { 16 });
            if layout.id == c {
                assert_eq!(report.user_width(Raw::Bits10), Some(4));
                assert_eq!(report.user_width(Raw::Bits12), None);
                assert_eq!(report.width(), None);
            } else {
                assert_eq!(report.width(), Some(8));
                assert_eq!(report.user_width(Raw::Bits10), None);
            }
            let mut received = vec![0; expected.len()];
            frame.copy(&mut received).unwrap();
            assert_eq!(received, expected);
        }
    }
}

#[test]
fn encoder_accepts_explicit_interleaving_and_retries_bad_rows() {
    let lanes = Lanes::new(Phy::Cphy, &[1, 2]).unwrap();
    let [a, _, b] = fixtures(lanes);
    let mux = Multiplex::new([a, b]).unwrap();
    let mut out = vec![0; mux.encoded_bytes()];
    {
        let mut encoder = mux.start(65535, &mut out).unwrap();
        encoder.row(1, &[11; 5]).unwrap();
        assert_eq!(encoder.row(1, &[1, 2]), Err(Error::WordCount));
        assert_eq!(encoder.row(2, &[0; 10]), Err(Error::Length));
        assert_eq!(encoder.rows(), &[0, 1]);
        assert_eq!(encoder.finish(), Err(Error::Incomplete));
    }
    let mut encoder = mux.start(2, &mut out).unwrap();
    encoder.row(1, &[1; 5]).unwrap();
    encoder.row(0, &[2; 10]).unwrap();
    encoder.row(1, &[3; 5]).unwrap();
    assert_eq!(encoder.row(1, &[4; 5]), Err(Error::Length));
    for n in 4..7 {
        encoder.row(0, &[n; 10]).unwrap();
    }
    assert_eq!(encoder.finish(), Ok(mux.encoded_bytes()));
    let rows = |layout: Layout| {
        Frame::read(lanes, layout.id, &out)
            .unwrap()
            .0
            .rows()
            .map(|row| row[0])
            .collect::<Vec<_>>()
    };
    assert_eq!(rows(a), [2, 4, 5, 6]);
    assert_eq!(rows(b), [1, 3]);
}

#[test]
fn invalid_plans_and_buffers_fail_before_output() {
    let [a, b, c] = fixtures(Lanes::new(Phy::Dphy, &[1, 0]).unwrap());
    assert_eq!(Multiplex::new([]), Err(Error::Length));
    assert_eq!(Multiplex::new([a, b, a]), Err(Error::Ambiguous));
    assert_eq!(
        Multiplex::new([a, Layout { markers: true, ..c }]),
        Err(Error::Ambiguous)
    );
    let wrong = Layout {
        lanes: Lanes::new(Phy::Dphy, &[0, 1]).unwrap(),
        ..b
    };
    assert_eq!(Multiplex::new([a, wrong]), Err(Error::Lanes));
    let plan = Multiplex::new([a, b, c]).unwrap();
    assert_eq!(plan.payload_rate(0, 1), None);
    assert_eq!(plan.payload_rate(1, 0), None);
    let n = plan.encoded_bytes();
    let mut out = vec![0x23; n];
    assert_eq!(
        plan.write(0, [&[0; 40], &[0; 40], &[0; 9]], &mut out),
        Err(Error::Length)
    );
    assert_eq!(
        plan.write(0, [&[0; 40], &[0; 40], &[0; 10]], &mut out[..n - 1]),
        Err(Error::Length)
    );
    assert_eq!(out, vec![0x23; n]);
}

proptest! {
    #[test]
    fn independent_stream_rates_and_sizes(
        c in any::<bool>(),a in 1..17u16,b in 1..17u16,z in 1..17u16,
        clock in 1..=u32::MAX,cycles in 1..=u64::MAX,seq in any::<u16>(),
    ){
        let lanes=Lanes::new(if c {Phy::Cphy}else{Phy::Dphy},&[0,1]).unwrap();
        let mut layouts=fixtures(lanes);
        for (l,rows) in layouts.iter_mut().zip([a,b,z]) { l.rows=rows; }
        let plan=Multiplex::new(layouts).unwrap();
        let mut dst=vec![0;plan.encoded_bytes()];
        let data=layouts.map(|l|(0..l.payload_bytes()).map(|i|i as u8).collect::<Vec<_>>());
        let n=plan.write(seq,data.each_ref().map(Vec::as_slice),&mut dst).unwrap();
        prop_assert_eq!(n,dst.len());
        let rate=(n as u128 *8*u128::from(clock)).div_ceil(u128::from(cycles));
        prop_assert_eq!(plan.payload_rate(clock,cycles),u64::try_from(rate).ok());
        for (l,expected) in layouts.into_iter().zip(data){
            let frame=Frame::read(lanes,l.id,&dst).unwrap().0;
            prop_assert_eq!(frame.report().number,seq);
            prop_assert_eq!(frame.rows().flatten().copied().collect::<Vec<_>>(),expected);
        }
    }
}
