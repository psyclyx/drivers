//! MAP datagram and aggregate wire vectors.
use hw::{BusAddr, ByteSource, DmaBytes, dma::HostDma};
use proptest::prelude::*;
use qmap::{Checksum, Envelope, Error, Header, Insertion, Metadata, Mode, Trailer, View, padding};
#[test]
fn short_buffers_untouched() {
    let mut dst = [0xa5; 16];
    let e = Envelope::new(3, false, Metadata::None, 11, 2).unwrap();
    assert_eq!(e.prepare(&mut dst), Err(Error::Space));
    assert_eq!(e.write(&[1; 12], &mut dst), Err(Error::Length));
    assert_eq!(e.prefix(&mut dst[..3]), Err(Error::Space));
    assert_eq!(e.suffix(&mut dst[..1]), Err(Error::Space));
    assert_eq!(dst, [0xa5; 16]);
    let mut out = [0x66; 18];
    assert_eq!(e.prepare(&mut out).unwrap(), [0x66; 11]);
    assert_eq!(out[..4], [2, 3, 0, 13]);
    assert_eq!(out[15..], [0, 0, 0x66]);
    assert_eq!(e.payload(), 11);
    assert_eq!(e.size(), 17);
    let view = View::new(&out).slice(1, 16).unwrap().slice(6, 2).unwrap();
    assert_eq!(view.offset(), 7);
    assert_eq!(view.field::<2>(0), Ok([0x66; 2]));
    assert!(view.slice(usize::MAX, 0).is_err());
    assert!(view.slice(2, usize::MAX).is_err());
    assert_eq!(view.copy(&mut [1]), Err(Error::Space));
}
#[test]
fn uplink_ip_checksum_insertion() {
    let ins = Insertion {
        start: 20,
        offset: 6,
        udp: true,
        enabled: true,
    };
    let e = Envelope::new(19, false, Metadata::Insert(ins), 28, 0).unwrap();
    let mut b = [0; 36];
    assert_eq!(e.prefix(&mut b), Ok(8));
    assert_eq!(b[..8], [0, 19, 0, 28, 0, 20, 0xc0, 6]);
    let got = Mode::UplinkV4.parse(&b).unwrap();
    assert_eq!(got.metadata(), Metadata::Insert(ins));
    assert_eq!(got.payload().len(), 28);
    assert_eq!(Mode::Plain.parse(&b).unwrap_err(), Error::Length);
    b[7] = 7;
    assert_eq!(Mode::UplinkV4.parse(&b).unwrap_err(), Error::Checksum);
    assert_eq!(
        Insertion {
            offset: 0x4000,
            ..ins
        }
        .bytes(),
        Err(Error::Checksum)
    );
    assert_eq!(
        Envelope::new(0, true, Metadata::Insert(Insertion::NONE), 20, 0),
        Err(Error::Mode)
    );
}
#[test]
fn aggregate_over_dma() {
    let wire = [
        2, 4, 0, 4, 0xa, 0xb, 0, 0, 0, 1, 0, 2, 0, 2, 0x56, 0x78, 0, 6, 0, 1, 0xc, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 2, 0, 3, 0, 1,
    ];
    let mem = HostDma::new(wire, BusAddr(0x2000));
    let source = DmaBytes(&mem);
    let mut f = Mode::DownlinkV4.frames(&source);
    let first = f.next().unwrap().unwrap();
    let trailer = Trailer {
        valid: true,
        start: 2,
        length: 2,
        value: 0x5678,
    };
    assert_eq!(first.payload().field::<2>(0), Ok([0xa, 0xb]));
    assert_eq!(first.metadata(), Metadata::Trailer(trailer));
    assert_eq!(first.wire().len(), 16);
    assert_eq!(f.consumed(), 16);
    let mut scratch = [0; 16];
    first
        .envelope()
        .write(&first.payload(), &mut scratch)
        .unwrap();
    assert_eq!(scratch, wire[..16]);
    let second = f.next().unwrap().unwrap();
    assert_eq!(second.payload().offset(), 20);
    assert_eq!(second.payload().field(0), Ok([0xc]));
    assert_eq!(second.header().mux, 6);
    assert_eq!(f.consumed(), 29);
    assert!(matches!(f.next(), Some(Err(Error::Short))));
    assert_eq!(f.consumed(), 29);
    assert!(f.next().is_none());
    assert_eq!(
        Mode::DownlinkV4.at(&source, usize::MAX).unwrap_err(),
        Error::Short
    );
}
#[test]
fn v5_optional_extension() {
    let mut wire = [0x41, 1, 0, 4, 4, 0xa0, 0, 0, 1, 2, 3, 0];
    let f = Mode::V5.parse(&wire).unwrap();
    assert_eq!(Mode::V5.size(&wire[..5]), Ok(12));
    assert_eq!(Mode::V5.size(&wire[..4]), Err(Error::Short));
    assert_eq!(
        f.metadata(),
        Metadata::Check(Checksum {
            valid: true,
            priority: true
        })
    );
    assert_eq!(f.payload().field(0), Ok([1, 2, 3]));
    assert_eq!(Mode::UplinkV4.parse(&wire).unwrap_err(), Error::Mode);
    assert_eq!(
        Mode::V5.parse(&[0, 7, 0, 1, 9]).unwrap().metadata(),
        Metadata::None
    );
    for v in [0, 1, 3, 5, 6, 0xfe] {
        wire[4] = v;
        assert_eq!(Mode::V5.size(&wire), Err(Error::Extension));
    }
}
#[test]
fn length_and_alignment() {
    for (bytes, error) in [
        ([0, 1, 0, 0], Error::Length),
        ([1, 1, 0, 1], Error::Padding),
        ([0xc0, 0, 0, 1], Error::Mode),
    ] {
        assert_eq!(Header::read(bytes), Err(error));
    }
    for n in [0, 3, 33, 65, 128] {
        assert_eq!(padding(43, n), Err(Error::Padding));
    }
    assert_eq!(padding(usize::MAX, 64), Ok(1));
    for (n, pad, error) in [
        (0, 1, Error::Padding),
        (1, 64, Error::Padding),
        (65535, 1, Error::Length),
        (usize::MAX, 0, Error::Length),
    ] {
        assert_eq!(Envelope::new(0, false, Metadata::None, n, pad), Err(error));
    }
    let e = Envelope::new(0xff, false, Metadata::None, 65472, 63).unwrap();
    assert_eq!(e.header().bytes(), Ok([63, 255, 255, 255]));
    assert_eq!(e.size(), 65539);
}

proptest! {
 #[test]
 fn roundtrip_modes(payload in proptest::collection::vec(any::<u8>(),1..500),mux in any::<u8>(),power in 0..=6u8,valid in any::<bool>(),priority in any::<bool>()){
 let pad=padding(payload.len(),1<<power).unwrap();
 for (mode,meta) in [(Mode::Plain,Metadata::None),(Mode::UplinkV4,Metadata::Insert(Insertion::NONE)),(Mode::DownlinkV4,Metadata::Trailer(Trailer{valid,start:0,length:payload.len() as u16,value:17})),(Mode::V5,Metadata::Check(Checksum{valid,priority}))]{
 let e=Envelope::new(mux,false,meta,payload.len(),pad).unwrap();let mut out=vec![0x55;e.size()];
 let n=e.write(payload.as_slice(),&mut out).unwrap();prop_assert_eq!(n,e.size());
 let f=mode.parse(out.as_slice()).unwrap();prop_assert_eq!(f.envelope(),e);prop_assert_eq!(f.wire().len(),n);
 let mut got=vec![0;f.payload().len()];f.payload().copy(&mut got).unwrap();prop_assert_eq!(&got,&payload);
 prop_assert!(mode.parse(&out[..n-1]).is_err());
 }
 }

 #[test]
 fn foreign_input(raw in proptest::collection::vec(any::<u8>(),0..200)){
 for mode in [Mode::Plain,Mode::V5,Mode::UplinkV4,Mode::DownlinkV4]{
 let iter=mode.frames(raw.as_slice());
 let mut n=0;
 for f in iter.flatten(){
 n+=f.wire().len();
 prop_assert!(n<=raw.len());prop_assert!(!f.payload().is_empty());
 if let Ok(command)=qmap::control::Command::parse(f) {
 let _=qmap::control::Flow::parse(command);
 let _=qmap::control::Marker::parse(command,qmap::control::Order::Little);
 let _=qmap::dfc::Packet::parse(command);
 }
 }
 }
 }
}
