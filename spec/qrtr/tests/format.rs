//! Independent v1/v2 vectors and length oracles.
use proptest::prelude::*;
use qrtr::{
    Address, BROADCAST, CONTROL, Command, Error, Frame, Header, Kind, Server, Service, Version,
    padded, peek_size,
};

#[test]
fn linux_hello() {
    let mut raw = [0; 52];
    let h = Header::new(
        Kind::Hello,
        Address::control(1),
        Address::control(BROADCAST),
    );
    assert_eq!(h.encode(&mut raw, &Command::Hello.bytes()), Ok(52));
    let fields = [
        1u32,
        2,
        1,
        0xffff_fffe,
        0,
        20,
        u32::MAX,
        0xffff_fffe,
        2,
        0,
        0,
        0,
        0,
    ];
    assert_eq!(
        raw.as_slice(),
        fields
            .into_iter()
            .flat_map(u32::to_le_bytes)
            .collect::<Vec<_>>()
    );
    raw[28..32].copy_from_slice(&0xffffu32.to_le_bytes());
    let f = Frame::parse(&raw).unwrap();
    assert_eq!(f.header, h);
    assert_eq!(Command::parse(f.header.kind, f.payload), Ok(Command::Hello));
    assert_eq!(Command::parse(Kind::Bye, f.payload), Err(Error::Command));
    assert_eq!(
        Command::parse(Kind::Hello, &[2, 0, 0, 0]),
        Ok(Command::Hello)
    );
}
#[test]
fn compact_extensions() {
    let mut b = [
        3, 2, 0, 4, 4, 0, 0, 0, 15, 0, 254, 255, 1, 0, 255, 255, 1, 2, 3, 4, 2, 0, 0, 0,
    ];
    let f = Frame::parse(&b).unwrap();
    assert_eq!(f.options, &[1, 2, 3, 4]);
    assert_eq!(f.header.source, Address::control(15));
    assert_eq!(f.header.destination.port, CONTROL);
    assert_eq!(peek_size(&b[..16]), Ok(24));
    b[3] = 1;
    assert_eq!(Frame::parse(&b), Err(Error::Length));
    b[3] = 4;
    b[14] = 0;
    assert_eq!(Frame::parse(&b), Err(Error::Address));
    let h = Header {
        version: Version::V2,
        ..Header::new(Kind::Data, Address::new(9, 1), Address::new(2, 0x10000))
    };
    let old = b;
    assert_eq!(h.encode(&mut b, &[0]), Err(Error::Address));
    assert_eq!(b, old);
}
#[test]
fn processor_departure() {
    assert_eq!(&Command::DelProc(4).bytes()[4..8], &0x1eddu32.to_le_bytes());
    let mut p = Command::DelProc(0xdead_beef).bytes();
    p[10] ^= 1;
    assert_eq!(Command::parse(Kind::DelProc, &p), Err(Error::Checksum));
    for (kind, bytes) in [
        (Kind::NewServer, 20),
        (Kind::DelClient, 12),
        (Kind::DelLookup, 12),
        (Kind::Hello, 4),
    ] {
        let mut b = [0; 20];
        b[0] = kind as u8;
        for n in 0..bytes {
            assert!(Command::parse(kind, &b[..n]).is_err());
        }
    }
}
proptest! {
    #[test]
    fn wire_roundtrip(a in any::<u16>(),b in 0u16..0xfffe,compact in any::<bool>(),confirm in any::<bool>(),p in prop::collection::vec(any::<u8>(),1..96),words in 0usize..4){
        let version=if compact{Version::V2}else{Version::V1};
        let options=vec![0xdd;if compact {4*words}else{0}];
        let h=Header{confirm,version,..Header::new(Kind::Data,Address::new(u32::from(a)%0xffff,u32::from(b)),Address::new(1,2))};
        let frame=Frame{header:h,options:&options,payload:&p};
        let mut buf=[0xcc;160];
        let total=frame.encode(&mut buf).unwrap();
        let off=(if compact{16}else{32})+options.len();
        prop_assert_eq!(total,off+p.len().div_ceil(4)*4);
        prop_assert_eq!(peek_size(&buf),Ok(total));
        prop_assert!(buf[off+p.len()..total].iter().all(|b|*b==0));
        prop_assert_eq!(buf[total],0xcc);
        if words==0||!compact{
            let mut inplace=[0xcc;160];
            inplace[off..off+p.len()].copy_from_slice(&p);
            prop_assert_eq!(h.write(&mut inplace,p.len()),Ok(total));
            prop_assert_eq!(inplace,buf);
        }
        prop_assert_eq!(Frame::parse(&buf[..total]),Ok(frame));
        prop_assert!(Frame::parse(&buf[..total-1]).is_err());
    }
    #[test]
    fn controls(id in any::<u32>(),v in any::<u8>(),instance in 0u32..0x0100_0000,n in any::<u32>(),p in any::<u32>()){
        let service=Service::qmi(id,v,instance).unwrap();
        prop_assert_eq!(service.qmi_parts(),(v,instance));
        prop_assert!(Service{id:0,instance:0}.matches(service),"wildcard");
        prop_assert_eq!(service.matches(Service{id:1,instance:0}),(id==0||id==1)&&instance==0&&v==0);
        let address=Address::new(n,p);
        let s=Server{address,service};
        for c in [Command::Hello,Command::Bye,Command::Exit,Command::Ping,Command::NewLookup(service),Command::DelLookup(service),Command::NewServer(s),Command::DelServer(s),Command::DelClient(address),Command::ResumeTx(address),Command::DelProc(n)]{
            prop_assert_eq!(Command::parse(c.kind(),&c.bytes()),Ok(c));
        }
    }
    #[test]
    fn arbitrary(b in prop::collection::vec(any::<u8>(),0..100),n in any::<usize>()){
        let _=peek_size(&b);
        if let Ok(f)=Frame::parse(&b){prop_assert!(!f.payload.is_empty());prop_assert_eq!(peek_size(&b),Ok(b.len()));}
        for k in [Kind::Hello,Kind::NewServer,Kind::ResumeTx,Kind::DelProc]{let _=Command::parse(k,&b);}
        let want=if n==0||n>u32::MAX as usize{None}else{n.div_ceil(4).checked_mul(4)};
        prop_assert_eq!(padded(n).ok(),want);
    }
}
