//! Wire vectors and routing.
use apr::{Address, Error, HEADER, Header, Kind, Packet, Reply, domain, service};
use proptest::prelude::*;

#[test]
fn q6core_command_fields() {
    let cmd = Header::adsp(service::CORE, 0x1001, 0x4321, 0x1234_5678, 0x0001_290c);
    let mut dst = [0xaa; 28];
    assert_eq!(cmd.encode(&mut dst, &[1, 2, 3]), Ok(23));
    assert_eq!(
        dst,
        [
            0x50, 2, 23, 0, 3, 5, 1, 16, 3, 4, 0x21, 0x43, 0x78, 0x56, 0x34, 0x12, 0x0c, 0x29, 1,
            0, 1, 2, 3, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa
        ]
    );
    assert_eq!(Packet::parse(&dst), Err(Error::Length));
    assert_eq!(Packet::parse(&dst[..23]).unwrap().header, cmd);
}
#[test]
fn rejects_invalid_header_without_modification() {
    let cmd = Header::adsp(service::ASM, 0, 0, 12, 4);
    let mut short = [55; 24];
    assert_eq!(cmd.write(&mut short, usize::MAX), Err(Error::Length));
    assert_eq!(cmd.write(&mut short, 5), Err(Error::Space));
    let mut bad = cmd;
    bad.source.service = 23;
    assert_eq!(bad.write(&mut short, 4), Err(Error::Address));
    assert_eq!(short, [55; 24]);
    cmd.write(&mut short, 4).unwrap();
    for (i, v, e) in [
        (0, 0x52, Error::Header),
        (0, 0x41, Error::Header),
        (0, 0x70, Error::Length),
        (1, 4, Error::Header),
        (2, 20, Error::Length),
        (5, 6, Error::Address),
        (8, 23, Error::Address),
    ] {
        let mut data = short;
        data[i] = v;
        assert_eq!(Packet::parse(&data), Err(e));
    }
    short[0] = 0x61;
    let packet = Packet::parse(&short).unwrap();
    assert_eq!(packet.version, 1);
    assert_eq!(packet.extension, [55; 4]);
    assert_eq!(packet.payload, []);
}
#[test]
fn accepted_result_and_service_response() {
    let cmd = Header::adsp(service::ADM, 0, 12, 1, 0x0001_0326);
    let mut dst = [0; 28];
    let ack = cmd.response(apr::RSP_ACCEPTED);
    ack.encode(&mut dst, &cmd.opcode.to_le_bytes()).unwrap();
    assert_eq!(
        Packet::parse(&dst[..24]).unwrap().reply_to(cmd),
        Ok(Some(Reply::Accepted))
    );
    cmd.response(apr::BASIC_RSP_RESULT)
        .encode(&mut dst, &cmd.opcode.to_le_bytes())
        .unwrap();
    assert_eq!(
        Packet::parse(&dst[..24]).unwrap().reply_to(cmd),
        Err(Error::Reply)
    );
    cmd.response(0x100).encode(&mut dst, &[9; 8]).unwrap();
    assert_eq!(
        Packet::parse(&dst).unwrap().reply_to(cmd),
        Ok(Some(Reply::Service {
            opcode: 0x100,
            payload: &[9; 8]
        }))
    );
    dst[1] = 0;
    assert_eq!(Packet::parse(&dst).unwrap().reply_to(cmd), Ok(None));
}
#[test]
fn modem_voice_and_full_length() {
    let h = Header {
        kind: Kind::NonSequential,
        source: Address::new(domain::APPS, apr::modem::MVM, 0x11),
        destination: Address::new(domain::MODEM, apr::modem::MVM, 0x22),
        token: 0,
        opcode: 42,
    };
    let mut dst = vec![0; u16::MAX as usize];
    assert_eq!(h.write(&mut dst, apr::MAX_PAYLOAD).unwrap(), dst.len());
    assert_eq!(Packet::parse(&dst).unwrap().header, h);
}
proptest! {
#[test]
fn all_fields(kind in 0u8..4,svc in 0u8..23,src in any::<u16>(),dest in any::<u16>(),token in any::<u32>(),op in any::<u32>(),bytes in prop::collection::vec(any::<u8>(),0..256)){
let mut h=Header::adsp(svc,src,dest,token,op);
h.kind=[Kind::Event,Kind::Response,Kind::Sequential,Kind::NonSequential][usize::from(kind)];
let mut packet=vec![0;HEADER+bytes.len()];
let n=h.encode(&mut packet,&bytes).unwrap();
prop_assert_eq!(n,packet.len());
prop_assert_eq!(packet[1],kind);
let parsed=Packet::parse(&packet).unwrap();
prop_assert_eq!(parsed.header,h);
prop_assert_eq!(parsed.payload,&bytes);
}
#[test]
fn result_is_routed_by_token_address_and_opcode(token in any::<u32>(),opcode in any::<u32>(),status in any::<u32>(),port in any::<u16>()){
let cmd=Header::adsp(service::AFE,port,17,token,opcode);
let mut dst=[0;28];
cmd.result(&mut dst,status).unwrap();
let packet=Packet::parse(&dst).unwrap();
prop_assert_eq!(packet.reply_to(cmd),Ok(Some(Reply::Result(status))));
for field in 0..4{
let mut other=cmd;
match field{0=>other.token^=1,1=>other.source.port^=1,2=>other.destination.port^=1,_=>other.opcode^=1}
prop_assert_eq!(packet.reply_to(other),Ok(None));
}
}
#[test]
fn arbitrary_bytes(data in prop::collection::vec(any::<u8>(),0..130)){
if let Ok(packet)=Packet::parse(&data){prop_assert_eq!(HEADER+packet.extension.len()+packet.payload.len(),data.len());}
}
}
