//! Wire vectors and reply matching.
use gpr::{Address, Class, Error, HEADER, Header, Packet, Reply, domain, service};
use proptest::prelude::*;

#[test]
fn spf_state_query_bytes() {
    // __spf_core_is_apm_ready() with a token.
    let cmd = Header::adsp(service::CORE, 1, 0x1234_5678, 0x0100_1021);
    let mut dst = [0xaa; 28];
    assert_eq!(cmd.encode(&mut dst, &[]), Ok(24));
    assert_eq!(
        dst,
        [
            0x60, 24, 0, 0, 2, 3, 0, 0, 3, 0, 0, 0, 1, 0, 0, 0, 0x78, 0x56, 0x34, 0x12, 0x21, 0x10,
            0, 1, 0xaa, 0xaa, 0xaa, 0xaa
        ]
    );
    assert_eq!(Packet::parse(&dst), Err(Error::Length));
    assert_eq!(Packet::parse(&dst[..24]).unwrap().header, cmd);
}
#[test]
fn classes() {
    for (op, class) in [
        (0x0100_1021, Some(Class::Command)),
        (gpr::BASIC_RSP_RESULT, Some(Class::Response)),
        (0x0300_1000, Some(Class::Event)),
        (0x0400_100a, Some(Class::Data)),
        (0x1500_1004, Some(Class::DataResponse)),
        (0x0600_1000, Some(Class::DataEvent)),
        (0x0800_1026, None),
        (0, None),
    ] {
        assert_eq!(Class::of(op), class);
    }
    assert!(Class::Command.is_request() && Class::Data.is_request());
    assert!(!Class::Event.is_request());
}
#[test]
fn invalid_input_changes_nothing() {
    let cmd = Header::adsp(service::PRM, 2, 12, 4);
    let mut short = [55; 28];
    assert_eq!(cmd.write(&mut short, usize::MAX), Err(Error::Length));
    assert_eq!(cmd.write(&mut short, 5), Err(Error::Space));
    let mut bad = cmd;
    bad.source.domain = 0;
    assert_eq!(bad.write(&mut short, 4), Err(Error::Domain));
    assert_eq!(short, [55; 28]);
    cmd.write(&mut short, 4).unwrap();
    for (i, v, e) in [
        (0, 0x62, Error::Header),
        (0, 0x50, Error::Header),
        (0, 0x80, Error::Length),
        (1, 24, Error::Length),
        (3, 1, Error::Length),
        (4, 6, Error::Domain),
        (5, 0, Error::Domain),
    ] {
        let mut data = short;
        data[i] = v;
        assert_eq!(Packet::parse(&data), Err(e));
    }
    short[0] = 0x71;
    let packet = Packet::parse(&short).unwrap();
    assert_eq!((packet.version, packet.extension), (1, &[55; 4][..]));
    assert_eq!(packet.payload, []);
}
#[test]
fn accepted_result_and_specific_response() {
    let cmd = Header::adsp(service::PRM, 2, 1, 0x0100_100f);
    let mut dst = [0; 32];
    cmd.response(gpr::BASIC_EVT_ACCEPTED)
        .encode(&mut dst, &cmd.opcode.to_le_bytes())
        .unwrap();
    assert_eq!(
        Packet::parse(&dst[..28]).unwrap().reply_to(cmd),
        Ok(Some(Reply::Accepted))
    );
    cmd.response(gpr::BASIC_RSP_RESULT)
        .encode(&mut dst, &cmd.opcode.to_le_bytes())
        .unwrap();
    assert_eq!(
        Packet::parse(&dst[..28]).unwrap().reply_to(cmd),
        Err(Error::Reply)
    );
    cmd.response(0x0200_1002).encode(&mut dst, &[9; 8]).unwrap();
    assert_eq!(
        Packet::parse(&dst).unwrap().reply_to(cmd),
        Ok(Some(Reply::Specific {
            opcode: 0x0200_1002,
            payload: &[9; 8]
        }))
    );
    cmd.response(0x0300_1000).encode(&mut dst, &[9; 8]).unwrap();
    assert_eq!(Packet::parse(&dst).unwrap().reply_to(cmd), Ok(None));
}
proptest! {
    #[test]
    fn all_fields(src in 1u8..6, dst in 1u8..6, ports in any::<(u32, u32)>(), client: u8,
        token: u32, opcode: u32, body in prop::collection::vec(any::<u8>(), 0..256)) {
        let h = Header {
            source: Address::new(src, ports.0),
            destination: Address::new(dst, ports.1),
            client, token, opcode,
        };
        let mut packet = vec![0; HEADER + body.len()];
        prop_assert_eq!(h.encode(&mut packet, &body).unwrap(), packet.len());
        let parsed = Packet::parse(&packet).unwrap();
        prop_assert_eq!(parsed.header, h);
        prop_assert_eq!(parsed.payload, &body);
    }
    #[test]
    fn a_result_matches_one_command(token: u32, opcode: u32, status: u32, port: u32) {
        let cmd = Header::adsp(port, 0x6001, token, opcode);
        let mut dst = [0; 32];
        cmd.result(&mut dst, status).unwrap();
        let packet = Packet::parse(&dst).unwrap();
        prop_assert_eq!(packet.reply_to(cmd), Ok(Some(Reply::Result(status))));
        for field in 0..5 {
            let mut other = cmd;
            match field {
                0 => other.token ^= 1,
                1 => other.source.port ^= 1,
                2 => other.destination.port ^= 1,
                3 => other.destination.domain = domain::CDSP,
                _ => other.opcode ^= 1,
            }
            prop_assert_eq!(packet.reply_to(other), Ok(None));
        }
    }
    #[test]
    fn arbitrary_bytes(data in prop::collection::vec(any::<u8>(), 0..130)) {
        if let Ok(p) = Packet::parse(&data) {
            prop_assert_eq!(HEADER + p.extension.len() + p.payload.len(), data.len());
        }
    }
}
