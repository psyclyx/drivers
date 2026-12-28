//! CoreSight v01 request and reply vectors.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, Status,
    coresight::{self, ASSIGN_ETR, ASSIGN_IDS, AssignEtr, AssignIds, Owner, SET_ETM, SetEtm},
};

#[test]
fn vector() {
    let mut dst = [0; coresight::REQUEST];
    let n = SetEtm(true).write(&mut dst, 0x301).unwrap();
    assert_eq!(dst[..n], [0, 1, 3, 0x2c, 0, 7, 0, 1, 4, 0, 1, 0, 0, 0]);
    let req = Message::parse(&dst).unwrap();
    let mut reply = [0; coresight::REPLY];
    let n = coresight::respond(&mut reply, req.header, Status::failure(0x34)).unwrap();
    assert_eq!(reply[..n], [2, 1, 3, 0x2c, 0, 7, 0, 2, 4, 0, 1, 0, 0x34, 0]);
    assert_eq!(
        coresight::status(Message::parse(&reply).unwrap()),
        Ok(Status::failure(0x34))
    );
}
#[test]
fn assignments() {
    let mut dst = [0; coresight::MAX_REQUEST];
    let etr = AssignEtr {
        etr: 1,
        owner: Owner::Modem,
        base: 0x1_2345_0000,
        size: 0x0200_0000,
    };
    let n = etr.write(&mut dst, 9).unwrap();
    // linux: CORESIGHT_QMI_ETR_ASSIGN_REQ_MAX_LEN
    assert_eq!(n, qmi::HEADER + 36);
    assert_eq!(dst[3..7], [0x42, 0, 36, 0]);
    assert_eq!(dst[7..21], [1, 4, 0, 1, 0, 0, 0, 2, 4, 0, 2, 0, 0, 0]);
    let msg = Message::parse(&dst[..n]).unwrap();
    assert_eq!(AssignEtr::parse(msg), Ok(etr));
    assert!(AssignIds::parse(msg).is_err());
    dst[17] = 3;
    assert!(AssignEtr::parse(Message::parse(&dst[..n]).unwrap()).is_err());

    let ids = AssignIds {
        name: b"modem-etm0",
        ids: &[36, 37],
    };
    let n = ids.write(&mut dst, 9).unwrap();
    assert_eq!(dst[3], 0x44);
    assert_eq!(dst[20..n], [2, 8, 0, 36, 37, 0, 0, 0, 0, 0, 0, 3, 1, 0, 2]);
    assert_eq!(
        AssignIds::parse(Message::parse(&dst[..n]).unwrap()),
        Ok(ids)
    );
    dst[n - 1] = 9;
    assert!(AssignIds::parse(Message::parse(&dst[..n]).unwrap()).is_err());
    for bad in [
        AssignIds { name: b"", ..ids },
        AssignIds {
            name: &[b'x'; 25],
            ..ids
        },
        AssignIds {
            name: b"a\0",
            ..ids
        },
        AssignIds { ids: &[], ..ids },
        AssignIds {
            ids: &[1; 9],
            ..ids
        },
    ] {
        assert!(bad.write(&mut dst, 1).is_err());
    }
    let full = AssignIds {
        name: &[b'x'; 24],
        ids: &[1; 8],
    };
    assert_eq!(full.write(&mut dst, 1), Ok(coresight::MAX_REQUEST));
    for id in [ASSIGN_ETR, ASSIGN_IDS] {
        let n = coresight::respond(&mut dst, Header::request(4, id), Status::OK).unwrap();
        let msg = Message::parse(&dst[..n]).unwrap();
        assert_eq!(coresight::status_of(msg, id), Ok(Status::OK));
        assert!(coresight::status(msg).is_err());
    }
}
#[test]
fn schema() {
    let mut bytes = [0; 48];
    for (id, tag, value) in [
        (SET_ETM, 1, 2),
        (SET_ETM, 1, u32::MAX),
        (SET_ETM, 2, 0),
        (0x2b, 1, 1),
    ] {
        let mut w = Builder::new(&mut bytes, Header::request(2, id)).unwrap();
        w.u32(tag, value).unwrap();
        let n = w.finish().unwrap();
        assert!(SetEtm::parse(Message::parse(&bytes[..n]).unwrap()).is_err());
    }
    for width in [1, 2, 3, 5, 8] {
        let mut w = Builder::new(&mut bytes, Header::request(2, SET_ETM)).unwrap();
        w.reserve(1, width).unwrap().fill(0);
        let n = w.finish().unwrap();
        assert!(SetEtm::parse(Message::parse(&bytes[..n]).unwrap()).is_err());
    }
    assert!(coresight::respond(&mut bytes, Header::request(2, 0x2b), Status::OK).is_err());
    assert!(
        coresight::respond(
            &mut bytes,
            Header::request(2, SET_ETM).response(),
            Status::OK
        )
        .is_err()
    );
}
proptest! {
    #[test]
    fn roundtrip(v in any::<bool>(),txn in any::<u16>(),error in any::<u16>()){
        let mut dst=[0;coresight::REQUEST];let mut response=[0;coresight::REPLY];
        for n in 0..dst.len(){prop_assert!(SetEtm(v).write(&mut dst[..n],txn).is_err());}
        let n=SetEtm(v).write(&mut dst,txn).unwrap();
        let msg=Message::parse(&dst[..n]).unwrap();
        prop_assert_eq!(SetEtm::parse(msg),Ok(SetEtm(v)));
        let result=if error==0{Status::OK}else{Status::failure(error)};
        let n=coresight::respond(&mut response,msg.header,result).unwrap();
        let ack=Message::parse(&response[..n]).unwrap();
        prop_assert_eq!(ack.header,msg.header.response());
        prop_assert_eq!(coresight::status(ack),Ok(result));
    }
}
