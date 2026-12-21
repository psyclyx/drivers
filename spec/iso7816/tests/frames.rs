//! Short and extended cases, T=1 prologues, checksums and ATR groups.
use iso7816::{
    Command, Error, Form, Header, MAX_COMMAND, MAX_RESPONSE, Response, Status,
    atr::Atr,
    t1::{Address, Block, Checksum, Control, Function, MAX_BLOCK},
};
use proptest::prelude::*;
const HEADER: Header = Header {
    cla: 0x80,
    ins: 0xf0,
    p1: 3,
    p2: 9,
};
#[test]
fn short_and_extended() {
    for (tail, form, data, le) in [
        (&[][..], Form::Short, &[][..], None),
        (&[0], Form::Short, &[], Some(256)),
        (&[2, 17, 18], Form::Short, &[17, 18], None),
        (&[2, 17, 18, 7], Form::Short, &[17, 18], Some(7)),
        (&[0, 0, 0], Form::Extended, &[], Some(65536)),
        (&[0, 0, 1], Form::Extended, &[], Some(1)),
        (&[0, 0, 2, 17, 18], Form::Extended, &[17, 18], None),
        (
            &[0, 0, 2, 17, 18, 0, 0],
            Form::Extended,
            &[17, 18],
            Some(65536),
        ),
    ] {
        let input = [&HEADER.bytes()[..], tail].concat();
        let command = Command::parse(&input).unwrap();
        assert_eq!(
            command,
            Command {
                header: HEADER,
                data,
                le,
                form
            }
        );
        let mut out = [0xa5; 16];
        let short = input.len() - 1;
        assert_eq!(command.encode(&mut out[..short]), Err(Error::Short));
        assert_eq!(out, [0xa5; 16]);
        let n = command.encode(&mut out).unwrap();
        assert_eq!(n, input.len());
        assert_eq!(&out[..n], &input);
    }
}
#[test]
fn boundaries() {
    let mut data = vec![0x55; 65535];
    let mut dst = vec![0; MAX_COMMAND];
    let command = Command::new(HEADER, &data, Some(65536)).unwrap();
    assert_eq!(command.encode(&mut dst), Ok(MAX_COMMAND));
    assert_eq!(Command::parse(&dst), Ok(command));
    data.push(0);
    assert!(Command::new(HEADER, &data, None).is_err());
    assert!(Command::new(HEADER, &[], Some(65537)).is_err());
    assert!(Command::new(HEADER, &[], Some(0)).is_err());
    let response = Response {
        data: &data,
        status: Status { sw1: 0x90, sw2: 0 },
    };
    assert_eq!(response.encode(&mut dst), Ok(MAX_RESPONSE));
    assert_eq!(Response::parse(&dst[..MAX_RESPONSE]), Ok(response));
    assert!(Response::parse(&dst).is_err());
    assert!(response.status.success());
    assert_eq!(Status { sw1: 0x61, sw2: 0 }.more(), Some(256));
    assert_eq!(Status { sw1: 0x6c, sw2: 17 }.corrected(), Some(17));
}
#[test]
fn inconsistent_lengths() {
    for tail in [
        &[0, 0][..],
        &[0, 0, 0, 8],
        &[2, 1],
        &[1, 2, 3, 4],
        &[0, 0, 1, 17, 9],
        &[0, 0, 2, 3],
    ] {
        assert!(Command::parse(&[&HEADER.bytes()[..], tail].concat()).is_err());
    }
    assert!(
        Command {
            form: Form::Extended,
            header: HEADER,
            data: &[],
            le: None
        }
        .size()
        .is_err()
    );
    assert_eq!(Response::parse(&[0x90]), Err(Error::Short));
}
#[test]
fn control_blocks() {
    let control = Control::Supervisory {
        response: false,
        function: Function::Reset,
    };
    let block = Block {
        address: Address::GTO,
        control,
        info: &[],
    };
    let mut buf = [0; MAX_BLOCK];
    let n = block.encode(&mut buf, Checksum::Lrc).unwrap();
    assert_eq!(&buf[..n], [0x12, 0xc5, 0, 0xd7]);
    assert_eq!(Block::parse(&buf[..n], Checksum::Lrc), Ok(block));
    assert_eq!(Checksum::Crc.value(b"123456789"), 0x6f91);
    assert_eq!(Address::GTO.reversed().bits(), 0x21);
    assert_eq!(Address::new(2, 1), Ok(Address::GTO));
    assert!(Address::new(8, 1).is_err());
    for pcb in [0x01, 0x02, 0x10, 0x21, 0x84, 0xa0, 0xd4, 0xfe] {
        assert_eq!(Control::decode(pcb), Err(Error::Control));
    }
    for (pcb, info) in [
        (0xc0, &[0][..]),
        (0x80, &[1]),
        (0xc1, &[]),
        (0xe1, &[255]),
        (0xc3, &[0]),
        (0xe3, &[1, 2]),
        (0x00, &[]),
        (0xe5, &[0; 33]),
    ] {
        assert_eq!(
            Block {
                control: Control::decode(pcb).unwrap(),
                info,
                ..block
            }
            .encode(&mut buf, Checksum::Lrc),
            Err(Error::Length)
        );
    }
}
#[test]
fn answer_to_reset() {
    let mut raw = [0x3b, 0x82, 0x81, 0x51, 64, 1, 0xaa, 0x55, 0];
    raw[8] = Checksum::Lrc.value(&raw[1..8]) as u8;
    let atr = Atr::parse(&raw).unwrap();
    assert_eq!(Atr::body(&raw[1..]), Ok(atr));
    assert!(atr.t1());
    assert_eq!(atr.ifsc, Some(64));
    assert_eq!(atr.crc, Some(true));
    assert_eq!(atr.historical, [0xaa, 0x55]);
    for end in 0..raw.len() {
        assert!(Atr::parse(&raw[..end]).is_err());
    }
    raw[8] ^= 1;
    assert_eq!(Atr::parse(&raw), Err(Error::Checksum));
    assert!(!Atr::parse(&[0x3f, 0]).unwrap().t1());
    assert!(Atr::body(&[0; 33]).is_err());
}
proptest! {
    #[test]
    fn apdus(data in proptest::collection::vec(any::<u8>(),0..300),le in proptest::option::of(1u32..=65536),long in any::<bool>()){
        let mut command=Command::new(HEADER,&data,le).unwrap();
        if long&&(!data.is_empty()||le.is_some()){command.form=Form::Extended;}
        let n=command.size().unwrap();
        let mut wire=vec![0;n];
        prop_assert_eq!(command.encode(&mut wire),Ok(n));
        prop_assert_eq!(Command::parse(&wire),Ok(command));
    }
    #[test]
    fn arbitrary_bytes(raw in proptest::collection::vec(any::<u8>(),0..90)){
        let mut dst=[0;90];
        if let Ok(cmd)=Command::parse(&raw){
            let n=cmd.encode(&mut dst).unwrap();
            prop_assert_eq!(&raw,&dst[..n]);
        }
        if let Ok(atr)=Atr::body(&raw){
            prop_assert!(atr.historical.len()<=15);
            prop_assert!(atr.protocols!=0);
        }
    }
    #[test]
    fn one_bit_corruption(info in proptest::collection::vec(any::<u8>(),1..=254), n in 0usize..4000, crc in any::<bool>()){
        let block=Block{address:Address::GTO,control:Control::Information{sequence:false,more:true},info:&info};
        let checksum=if crc{Checksum::Crc}else{Checksum::Lrc};
        let mut buf=[0;MAX_BLOCK];
        let len=block.encode(&mut buf,checksum).unwrap();
        prop_assert_eq!(Block::parse(&buf[..len],checksum),Ok(block));
        buf[n/8%len]^=1<<(n%8);
        prop_assert!(Block::parse(&buf[..len],checksum).is_err());
    }
}
