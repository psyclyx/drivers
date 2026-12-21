//! Tables from the public QTEE transport ABI and checked mutation cases.
use hw::{BusAddr, bytes::DmaBytes, dma::HostDma};
use proptest::prelude::*;
use qtee::{
    Arguments, Buffer, Class, Counts, Error, Header, Kind, MAX_ARGS, Message, Object, Operation,
    Status,
};
fn direct() -> Message {
    Message::plan(
        Kind::Direct,
        Object(3),
        Operation(0x10),
        Arguments {
            input: &[3],
            output: &[9, 5],
            objects: &[Object(2)],
            returned: 1,
        },
    )
    .unwrap()
}
#[test]
fn direct_wire_layout_and_dma_snapshot() {
    let msg = direct();
    assert_eq!(
        msg.words().collect::<Vec<_>>(),
        [3, 0x10, 0x1121, 56, 3, 64, 9, 80, 5, 2, 0, 0, 0, 0]
    );
    assert_eq!(msg.used(), 88);
    assert_eq!(msg.kind(), Kind::Direct);
    assert_eq!(msg.header().counts.total(), 5);
    let mut bytes = [0xfa; 88];
    msg.encode(&mut bytes).unwrap();
    assert_eq!(bytes[52..56], [0; 4]);
    assert_eq!(bytes[56..], [0xfa; 32]);
    let mem = HostDma::new(bytes, BusAddr(0));
    assert_eq!(Message::read(Kind::Direct, &DmaBytes(&mem)), Ok(msg));
}
#[test]
fn root_environment_and_reference_calls() {
    let mut environment = Message::plan(
        Kind::Direct,
        Object::ROOT,
        Operation::REGISTER,
        Arguments {
            objects: &[Object::NULL],
            returned: 1,
            ..Arguments::default()
        },
    )
    .unwrap();
    assert_eq!(
        environment.words().collect::<Vec<_>>(),
        [1, 5, 0x1100, 0, 0, 0, 0, 0]
    );
    environment.answer(&[], &[Object(100)]).unwrap();
    assert_eq!(environment.object(Class::Returned, 0), Ok(Object(100)));
    for op in [Operation::RELEASE, Operation::RETAIN] {
        let m = Message::plan(Kind::Direct, Object(100), op, Arguments::default()).unwrap();
        assert_eq!(m.used(), 16);
        assert_eq!(m.header().counts, Counts::EMPTY);
        assert_eq!(
            Message::plan(
                Kind::Direct,
                Object(100),
                op,
                Arguments {
                    input: &[1],
                    ..Arguments::default()
                }
            ),
            Err(Error::Count)
        );
    }
}
#[test]
fn short_outputs_preserve_reservations() {
    let m = direct();
    let mut reply = m.clone();
    reply.answer(&[1, 0], &[Object(18)]).unwrap();
    assert_eq!(
        reply.buffer(Class::Output, 1),
        Ok(Buffer {
            offset: 80,
            size: 0
        })
    );
    assert_eq!(reply.used(), m.used());
    let mut bytes = [0; 88];
    reply.encode(&mut bytes).unwrap();
    assert_eq!(m.read_reply(&bytes), Ok(reply));
}
#[test]
fn malicious_replies_cannot_change_input_references_or_extents() {
    let m = direct();
    let mut bytes = [0; 88];
    m.encode(&mut bytes).unwrap();
    for (word, value) in [
        (0, 4u32),
        (1, 0),
        (2, 0x1120),
        (3, 40),
        (4, 2),
        (5, 72),
        (6, 10),
        (7, 64),
        (8, 6),
        (9, 7),
    ] {
        let mut corrupt = bytes;
        corrupt[word * 4..word * 4 + 4].copy_from_slice(&value.to_le_bytes());
        assert!(m.read_reply(&corrupt).is_err(), "word {word}");
    }
    assert!(m.read_reply(&bytes[..87]).is_err());
    let mut rejected = m.clone();
    assert_eq!(rejected.answer(&[7, 6], &[Object(6)]), Err(Error::Length));
    assert_eq!(rejected, m);
    assert!(rejected.answer(&[0, 0], &[]).is_err());
    assert!(rejected.reject(Status::ERROR).is_err());
}
#[test]
fn callback_status_and_null_references() {
    let server = Object::host(16, 55).unwrap();
    let mut m = Message::plan(
        Kind::Callback,
        server,
        Operation(0),
        Arguments {
            input: &[1],
            returned: 1,
            ..Arguments::default()
        },
    )
    .unwrap();
    assert_eq!(m.used(), 40);
    assert_eq!(
        m.words().collect::<Vec<_>>(),
        [0, server.0, 0, 0x1001, 32, 1, 0, 0]
    );
    let request = m.clone();
    m.answer(&[], &[Object(9)]).unwrap();
    m.reject(Status::BAD_OBJECT).unwrap();
    assert_eq!(m.object(Class::Returned, 0), Ok(Object::NULL));
    assert_eq!(m.reject(Status::OK), Err(Error::Result));
    let mut bytes = [0; 40];
    m.encode(&mut bytes).unwrap();
    assert_eq!(
        request.read_reply(&bytes).unwrap().status(),
        Status::BAD_OBJECT
    );
}
#[test]
fn bad_requests_reject_before_payload_access() {
    let m = direct();
    let mut bytes = [0; 88];
    assert_eq!(m.encode(&mut bytes[..87]), Err(Error::Length));
    assert_eq!(bytes, [0; 88]);
    m.encode(&mut bytes).unwrap();
    for n in 0..88 {
        assert!(Message::read(Kind::Direct, &bytes[..n]).is_err());
    }
    for (word, value) in [
        (0, 0u32),
        (1, 65536),
        (2, 0x1_0000),
        (3, 57),
        (4, u32::MAX),
        (5, 56),
        (7, 88),
        (11, 1),
    ] {
        let mut bad = bytes;
        bad[word * 4..word * 4 + 4].copy_from_slice(&value.to_le_bytes());
        assert!(Message::read(Kind::Direct, &bad).is_err(), "word {word}");
    }
    let invalid = Header {
        object: Object::KERNEL,
        operation: Operation::SLEEP,
        counts: Counts::EMPTY,
    };
    assert_eq!(invalid.validate(Kind::Direct), Err(Error::Object));
    assert!(m.object(Class::Input, 0).is_err());
    assert!(m.buffer(Class::Object, 0).is_err());
    assert!(m.buffer(Class::Output, usize::MAX).is_err());
    assert!(
        Message::plan(
            Kind::Direct,
            Object(1),
            Operation(0),
            Arguments {
                input: &[u32::MAX],
                ..Arguments::default()
            }
        )
        .is_err()
    );
}
#[test]
fn full_table_respects_every_nibble() {
    let lengths = [1; 15];
    let args = Arguments {
        input: &lengths,
        output: &lengths,
        objects: &[Object(2); 15],
        returned: 15,
    };
    for (kind, id) in [(Kind::Direct, Object(2)), (Kind::Callback, Object::KERNEL)] {
        let m = Message::plan(kind, id, Operation(1), args).unwrap();
        assert_eq!(m.header().counts.total(), MAX_ARGS);
        assert_eq!(m.header().counts.raw(), 65535);
        assert_eq!(m.words().len(), 124);
        let mut payload = [0; 736];
        m.encode(&mut payload).unwrap();
        assert_eq!(Message::read(kind, &payload), Ok(m));
    }
    assert_eq!(Counts::new(1, 2, 3, 16), Err(Error::Count));
    assert_eq!(Counts::new(usize::MAX, 0, 0, 0), Err(Error::Count));
}
proptest! {
 #[test]
 fn planned_layout(input in proptest::collection::vec(0u32..=127,0..=15),output in proptest::collection::vec(0u32..=127,0..=15),ni in 0..=15usize,no in 0..=15usize){
    let objects=[Object(42);15];
    let msg=Message::plan(Kind::Direct,Object(5),Operation(7),Arguments{input:&input,output:&output,objects:&objects[..ni],returned:no}).unwrap();
    let mut bytes=vec![0;msg.used()];
    msg.encode(&mut bytes).unwrap();
    prop_assert_eq!(Message::read(Kind::Direct,&bytes[..]).unwrap(),msg.clone());
    let mut offset=msg.header().counts.payload(Kind::Direct);
    for(class,group)in [(Class::Input,input),(Class::Output,output)]{
        for (i,n) in group.iter().enumerate(){
            let b=msg.buffer(class,i).unwrap();
            prop_assert_eq!(b.offset as usize,offset);
            prop_assert_eq!(b.size,*n);
            offset+=(*n as usize).next_multiple_of(8);
        }
    }
    prop_assert_eq!(offset,msg.used());
 }
 #[test]
 fn untrusted_bytes_never_escape_the_region(bytes in proptest::collection::vec(any::<u8>(),0..1024)){
    for kind in [Kind::Callback,Kind::Direct]{
        if let Ok(msg)=Message::read(kind,&bytes[..]){
            prop_assert!(msg.used()<=bytes.len());
            prop_assert_eq!(msg.used()%8,0);
        }
    }
    let _result=direct().read_reply(&bytes[..]);
 }
}
