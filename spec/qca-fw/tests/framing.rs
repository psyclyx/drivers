//! Protocol boundaries, round trips and malformed targets.
use proptest::prelude::*;
use qca_fw::{board, htc, wmi};

#[test]
fn connect_prefix() {
    let c = htc::ConnectResponse {
        service: 0x100,
        status: 0,
        eid: 1,
        max_msg_size: 1024,
    };
    let mut b = [0xffu8; 12];
    b[..8].copy_from_slice(&c.encode());
    assert_eq!(b, [3, 0, 0, 1, 0, 1, 0, 4, 255, 255, 255, 255]);
    assert_eq!(htc::ConnectResponse::decode(&b[..8]), Ok(c));
    assert_eq!(htc::ConnectResponse::decode(&b), Ok(c));
    assert!(htc::ConnectResponse::decode(&b[..7]).is_err());
}

#[test]
fn trailer_modes() {
    let b = [2, 0, 0, 0, 1, 5, 0, 0, 2, 1, 0, 0, 255];
    let mut credits = vec![];
    assert!(htc::for_each_credit(&b, |r| credits.push(r)).is_err());
    assert_eq!(credits, [] as [htc::CreditReport; 0]);
    htc::credits(&b, true, |r| credits.push(r)).unwrap();
    assert_eq!(credits, [htc::CreditReport { eid: 2, credits: 1 }]);
}

#[test]
fn oversized_and_short_output_leave_command_untouched() {
    let mut b = [0x55u8; 32];
    let data = vec![0; 65_533];
    assert_eq!(
        wmi::build(&mut b, 1, &[(0, &data)]),
        Err(wmi::WmiError::TooLong(65_533))
    );
    assert_eq!(
        wmi::build(&mut b, 1, &[(0, &data[..25])]),
        Err(wmi::WmiError::NoRoom { need: 36, have: 32 })
    );
    assert_eq!(b, [0x55; 32]);
}

#[test]
fn nested_word_array() {
    let mut b = [0xff; 32];
    let mut w = wmi::Writer::command(&mut b, 0x0012_3456).unwrap();
    let mut nested = wmi::Writer::array(w.reserve(wmi::tag::ARRAY_STRUCT, 12).unwrap());
    nested.words(600, &[8, 4096]).unwrap();
    w.push(17, &[1]).unwrap();
    assert_eq!(w.finish(), 28);
    assert_eq!(
        b,
        [
            0x56, 0x34, 0x12, 0, 12, 0, 18, 0, 8, 0, 0x58, 2, 8, 0, 0, 0, 0, 16, 0, 0, 4, 0, 17, 0,
            1, 0, 0, 0, 255, 255, 255, 255
        ]
    );
}

#[test]
fn board_names_and_padding() {
    let mut b = [0; 64];
    let n = board::build(&mut b, b"ATH", [(1, &b"name"[..], &b"xyz"[..])]).unwrap();
    assert_eq!(n, 36);
    assert!(board::BoardFile::parse(&b, b"wrong").is_err());
    let parsed = board::BoardFile::parse(&b[..n], b"ATH").unwrap();
    assert_eq!(parsed.find(0, b"name"), Ok(None));
    assert_eq!(parsed.find(1, b"name"), Ok(Some(&b"xyz"[..])));
    b[28..32].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(
        board::BoardFile::parse(&b[..n], b"ATH")
            .unwrap()
            .find(1, b"name"),
        Err(board::BoardError::Length { at: 20 })
    );
}
proptest! {
    #[test]
    fn htc_fields(eid:u8,flags:u8,payload_len:u16,ctrl0:u8,ctrl1:u8,service:u16){
        let h=htc::Header{eid,flags,payload_len,ctrl0,ctrl1};
        prop_assert_eq!(htc::Header::decode(&h.encode()),Ok(h));
        let r=htc::Ready{credit_count:service,credit_size:payload_len,max_endpoints:eid};
        prop_assert_eq!(htc::Ready::decode(&r.encode()),Ok(r));
        let req=htc::ConnectService{service,flags:payload_len};
        prop_assert_eq!(htc::ConnectService::decode(&req.encode()),Ok(req));
        prop_assert_eq!(req.recv_alloc(),(payload_len>>8) as u8);
        let resp=htc::ConnectResponse{service,status:flags,eid,max_msg_size:payload_len};
        prop_assert_eq!(htc::ConnectResponse::decode(&resp.encode()),Ok(resp));
        let done=htc::SetupComplete{flags:u32::from(flags)};
        prop_assert_eq!(htc::message_id(&done.encode()),Ok(htc::msg::SETUP_COMPLETE_EX));
    }

    #[test]
    fn adversarial_reports(b in proptest::collection::vec(any::<u8>(),0..128)){
        if let Ok(f)=htc::Frame::parse(&b){
            prop_assert_eq!(f.payload.1,f.trailer.0);
            let mut bytes=0;
            if htc::for_each_credit(&b[f.trailer.0..f.trailer.1],|_|bytes+=4).is_ok(){
                prop_assert!(bytes<=f.trailer.1-f.trailer.0);
            }
        }
        for ie in board::ies(&b){
            let Ok((at,_,data))=ie else{break};
            prop_assert!(at+8+data.len()<=b.len());
        }
        let mut values=wmi::Tlvs::new(&b);
        while let Some(v)=values.next(){
            if v.is_err(){
                prop_assert!(values.next().is_none());
                break;
            }
            prop_assert!(values.offset()<=b.len());
        }
    }
    #[test]
    fn aligned_payloads(id:u32,tag:u16,value in proptest::collection::vec(any::<u8>(),0..128),name in proptest::collection::vec(any::<u8>(),1..32)){
        let mut b=[0u8;256];
        let n=wmi::build(&mut b,id,&[(tag,&value)]).unwrap();
        let (got,v)=wmi::split(&b[..n]).unwrap();
        prop_assert_eq!(got,id&0x00ff_ffff);
        let payload=wmi::Tlvs::find(v,tag).unwrap();
        prop_assert_eq!(payload.len(),value.len().next_multiple_of(4));
        prop_assert_eq!(&payload[..value.len()],value.as_slice());
        let n=board::build(&mut b,b"TEST",[(id,name.as_slice(),value.as_slice())]).unwrap();
        let file=board::BoardFile::parse(&b[..n],b"TEST").unwrap();
        let found=file.find(id,&name).unwrap();
        prop_assert_eq!(found,(!value.is_empty()).then_some(value.as_slice()));
    }
}
