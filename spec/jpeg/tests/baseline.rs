//! Baseline JPEG vectors, structural failures and entropy round trips.
use jpeg::{AC, DC, Error, Frame, Huffman, QUANT, Sampling, Tables, ZIGZAG, encode, parse, scaled};
use proptest::prelude::*;

const MODES: [Sampling; 6] = [
    Sampling::Gray,
    Sampling::Y444,
    Sampling::Y422,
    Sampling::Y422V,
    Sampling::Y420,
    Sampling::Y411,
];

fn flat(f: Frame) -> Vec<u8> {
    let t = Tables::quality(50).unwrap();
    let mut buf = vec![0; 2048];
    let n = encode(f, &t, &mut buf, |_, _, _| Ok(())).unwrap();
    buf.truncate(n);
    buf
}

#[test]
fn annex_k_and_gray_codeword() {
    let t = Tables::quality(50).unwrap();
    assert_eq!(t.quant[0], Some(QUANT[0]));
    assert_eq!(t.quant[1], Some(QUANT[1]));
    for d in &DC {
        d.validate().unwrap();
        assert_eq!(d.len(), 12);
    }
    for a in &AC {
        a.validate().unwrap();
        assert_eq!(a.len(), 162);
    }
    let mut order = ZIGZAG;
    order.sort_unstable();
    assert_eq!(order, core::array::from_fn(|i| i));
    let gray = flat(Frame::new(8, 8, Sampling::Gray));
    let mut t = Tables::quality(92).unwrap();
    let h = parse(gray.as_slice(), &mut t).unwrap();
    assert_eq!((h.sos, h.entropy), (296, 306));
    assert!(t.dc[1].is_none() && t.quant[1].is_none());
    // DC-zero 00, EOB 1010, two one bits, EOI.
    assert_eq!(&gray[h.entropy..], &[0x2b, 0xff, 0xd9]);
    assert_eq!(h.check_scan(gray.as_slice()), Ok(gray.len()));
}

#[test]
fn independent_selectors_and_sparse_codes() {
    let mut t = Tables::new();
    t.quant[3] = Some([22; 64]);
    t.dc[1] = Some(Huffman {
        counts: [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        symbols: [0; 12],
    });
    t.ac[0] = Some(Huffman {
        counts: [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        symbols: [0; 162],
    });
    let mut f = Frame::new(8, 8, Sampling::Gray);
    f.components[0].id = 42;
    f.components[0].quant = 3;
    f.components[0].dc = 1;
    let mut buf = [0; 256];
    let n = encode(f, &t, &mut buf, |_, q, _| {
        assert_eq!(q, &[22; 64]);
        Ok(())
    })
    .unwrap();
    assert_eq!(&buf[n - 3..n], &[63, 255, 217]);
    let mut parsed = Tables::new();
    let h = parse(&buf[..n], &mut parsed).unwrap();
    assert_eq!(h.frame, f);
    assert_eq!(t, parsed);
    assert_eq!(h.decode(&buf[..n], &parsed, |_, _, _| Ok(())), Ok(n));
    assert_eq!(
        encode(f, &t, &mut buf, |_, _, k| {
            k[1] = 1;
            Ok(())
        }),
        Err(Error::Coefficient)
    );
}

#[test]
fn prefix_tree_and_alphabet() {
    let mut a = AC[1];
    a.counts[0] = 2;
    assert_eq!(a.validate(), Err(Error::Table));
    a = AC[1];
    a.symbols[4] = a.symbols[5];
    assert_eq!(a.validate(), Err(Error::Table));
    a = AC[1];
    a.symbols[4] = 0x1b;
    assert_eq!(a.validate(), Err(Error::Table));
    let mut d = DC[0];
    d.symbols[3] = 12;
    assert_eq!(d.validate(), Err(Error::Table));
    d = DC[0];
    d.counts = [0; 16];
    assert_eq!(d.validate(), Err(Error::Table));
}

#[test]
fn app_comments_fill_and_trailing_bytes() {
    let mut buf = flat(Frame::new(8, 8, Sampling::Y422));
    let mut t = Tables::new();
    let before = parse(buf.as_slice(), &mut t).unwrap();
    let extra = [0xff, 0xff, 0xe1, 0, 4, 0xff, 0xd9, 0xff, 0xfe, 0, 2];
    buf.splice(2..2, extra);
    let end = buf.len();
    buf.extend_from_slice(&[7; 17]);
    let h = parse(buf.as_slice(), &mut t).unwrap();
    assert_eq!(h.sos, before.sos + extra.len());
    assert_eq!(h.check_scan(buf.as_slice()), Ok(end));
    assert_eq!(h.decode(buf.as_slice(), &t, |_, _, _| Ok(())), Ok(end));
    buf[6] = 1;
    assert_eq!(parse(buf.as_slice(), &mut t), Err(Error::Marker));
}

#[test]
fn every_truncation_fails() {
    let buf = flat(Frame::new(16, 8, Sampling::Y420));
    let mut t = Tables::new();
    let h = parse(buf.as_slice(), &mut t).unwrap();
    for n in 0..h.entropy {
        assert!(parse(&buf[..n], &mut t).is_err());
    }
    let h = parse(buf.as_slice(), &mut t).unwrap();
    for n in 0..buf.len() {
        assert!(h.check_scan(&buf[..n]).is_err());
        assert!(h.decode(&buf[..n], &t, |_, _, _| Ok(())).is_err());
    }
}

#[test]
fn frame_and_table_failures_do_not_write() {
    let valid = Frame::new(32, 64, Sampling::Y420);
    let mut buf = [0xa5; 600];
    let mut t = Tables::quality(96).unwrap();
    assert_eq!(valid.header_len(&t), Ok(589));
    assert_eq!(valid.write_header(&t, &mut buf[..588]), Err(Error::Space));
    let mut f = valid;
    f.components[1] = f.components[0];
    assert_eq!(f.write_header(&t, &mut buf), Err(Error::Frame));
    f = valid;
    f.components[2].dc = 4;
    assert_eq!(f.write_header(&t, &mut buf), Err(Error::Table));
    f = valid;
    f.width = 0;
    assert_eq!(f.write_header(&t, &mut buf), Err(Error::Frame));
    t.quant[1].as_mut().unwrap()[61] = 0;
    assert_eq!(valid.write_header(&t, &mut buf), Err(Error::Table));
    assert_eq!(buf, [0xa5; 600]);
}

#[test]
fn invalid_segments_and_unsupported_process() {
    let mut buf = flat(Frame::new(32, 16, Sampling::Y420));
    let mut t = Tables::new();
    let h = parse(buf.as_slice(), &mut t).unwrap();
    buf[h.sos + 6] = 0x20;
    assert_eq!(parse(buf.as_slice(), &mut t), Err(Error::Table));
    buf[h.sos + 6] = 0;
    buf[h.entropy - 1] = 1;
    assert_eq!(parse(buf.as_slice(), &mut t), Err(Error::Unsupported));
    buf[h.entropy - 1] = 0;
    let sof = buf.windows(2).position(|p| p == [0xff, 0xc0]).unwrap();
    buf[sof + 1] = 0xc2;
    assert_eq!(parse(buf.as_slice(), &mut t), Err(Error::Unsupported));
    buf[sof + 1] = 0xc0;
    buf[sof + 3] += 1;
    assert_eq!(parse(buf.as_slice(), &mut t), Err(Error::Marker));
    buf[7] = 0;
    assert_eq!(parse(buf.as_slice(), &mut t), Err(Error::Table));
}

#[test]
fn stuffed_bytes_zrl_restart_rollover_and_padding() {
    let mut f = Frame::new(160, 8, Sampling::Gray);
    f.restart = 1;
    let t = Tables::quality(93).unwrap();
    let mut buf = [0; 4096];
    let n = encode(f, &t, &mut buf, |_, _, k| {
        k[0] = 1023;
        k[63] = 1023;
        Ok(())
    })
    .unwrap();
    let mut parsed = Tables::new();
    let h = parse(&buf[..n], &mut parsed).unwrap();
    assert_eq!(h.check_scan(&buf[..n]), Ok(n));
    assert!(buf[h.entropy..n].windows(2).any(|p| p == [0xff, 0]));
    assert_eq!(
        h.decode(&buf[..n], &parsed, |_, _, k| {
            assert_eq!(k[0], 1023);
            assert!(k[1..63].iter().all(|&v| v == 0));
            assert_eq!(k[63], 1023);
            Ok(())
        }),
        Ok(n)
    );
    let rst = buf.windows(2).position(|p| p == [0xff, 0xd7]).unwrap();
    buf[rst + 1] = 0xd0;
    assert_eq!(h.check_scan(&buf[..n]), Err(Error::Restart));
    assert_eq!(
        h.decode(&buf[..n], &parsed, |_, _, _| Ok(())),
        Err(Error::Restart)
    );
    let mut bad = flat(Frame::new(8, 8, Sampling::Gray));
    let h = parse(bad.as_slice(), &mut parsed).unwrap();
    bad[h.entropy] &= !1;
    assert_eq!(
        h.decode(bad.as_slice(), &parsed, |_, _, _| Ok(())),
        Err(Error::Scan)
    );
}

#[test]
fn out_of_range_and_short_output() {
    let f = Frame::new(8, 8, Sampling::Gray);
    let t = Tables::quality(100).unwrap();
    let mut buf = [0; 512];
    for (k, v) in [(0, -1025), (0, 1024), (1, -1024), (63, i16::MIN)] {
        assert_eq!(
            encode(f, &t, &mut buf, |_, _, a| {
                a[k] = v;
                Ok(())
            }),
            Err(Error::Coefficient)
        );
    }
    for n in 306..309 {
        assert_eq!(
            encode(f, &t, &mut buf[..n], |_, _, _| Ok(())),
            Err(Error::Space)
        );
    }
}

proptest! {
    #[test]
    fn quality_is_monotone(base in 1u8..=255,q in 1u8..100){
        let low=scaled(base,q).unwrap();
        let high=scaled(base,q+1).unwrap();
        prop_assert!(low>=high&&high>=1);
        prop_assert_eq!(scaled(base,50),Ok(base));
    }

    #[test]
    fn grid_contains_edges(mode in 0usize..6,w in 1u16..=u16::MAX,h in 1u16..=u16::MAX,r in any::<u16>()){
        let mut f=Frame::new(w,h,MODES[mode]);f.restart=r;
        let (x,y)=f.grid();
        let (u,v)=f.sampling.factors();
        prop_assert_eq!(x,(w-1)/(8*u16::from(u))+1);
        prop_assert_eq!(y,(h-1)/(8*u16::from(v))+1);
        prop_assert_eq!(f.restarts(),if r==0{0}else{f.mcus().div_ceil(u32::from(r))-1});
        prop_assert_eq!(Sampling::from_factors(f.active().len(),u*16+v),Some(f.sampling));
    }

    #[test]
    fn arbitrary_blocks(mode in 0usize..6,w in 1u16..=24,h in 1u16..=19,r in 0u16..=5,q in 1u8..=100,
        k in proptest::collection::vec(-1023i16..=1023,64)){
        let mut f=Frame::new(w,h,MODES[mode]);f.restart=r;
        let t=Tables::quality(q).unwrap();
        let mut buf=vec![0;f.header_len(&t).unwrap()+f.scan_bound() as usize];
        let mut actual=Vec::new();
        let n=encode(f,&t,&mut buf,|loc,_,a|{
            actual.push(loc);
            a.copy_from_slice(&k);
            if loc.component==1{a[0]= -1024;}
            Ok(())
        }).unwrap();
        prop_assert_eq!(actual.len(),f.mcus() as usize*usize::from(f.sampling.blocks()));
        let mut t=Tables::new();
        let header=parse(&buf[..n],&mut t).unwrap();
        prop_assert_eq!(header.frame,f);
        prop_assert_eq!(header.check_scan(&buf[..n]),Ok(n));
        let mut next=actual.iter();
        let consumed=header.decode(&buf[..n],&t,|loc,_,a|{
            assert_eq!(next.next(),Some(&loc));
            assert_eq!(a[0],if loc.component==1{-1024}else{k[0]});
            assert_eq!(&a[1..],&k[1..]);
            Ok(())
        });
        prop_assert_eq!(consumed,Ok(n));
        prop_assert!(next.next().is_none());
    }

    #[test]
    fn mutated_stream_stays_bounded(i in any::<u16>(),value in any::<u8>()){
        let mut buf=flat(Frame::new(15,24,Sampling::Y411));
        let offset=usize::from(i)%buf.len();
        buf[offset]=value;
        let mut t=Tables::new();
        if let Ok(h)=parse(buf.as_slice(),&mut t){
            prop_assert!(h.sos<h.entropy&&h.entropy<=buf.len());
            if let Ok(end)=h.decode(buf.as_slice(),&t,|_,_,_|Ok(())){
                prop_assert_eq!(h.check_scan(buf.as_slice()),Ok(end));
            }
        }
    }
}
