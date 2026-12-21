//! Interchange vectors, field validation and checked in-place construction.
use proptest::prelude::*;
use protobuf::{
    Decoder, Error, MAX_FIELD, Message, Numeric, Result, Value, Writer, encode_varint, unzigzag,
    varint, varint_len, zigzag,
};

#[test]
fn protoc_record() {
    // Synthetic proto2 record independently serialized by protoc 36.2.
    let fixture = [
        0x08, 0xfb, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x01, 0x15, 0xef, 0xbe, 0xad,
        0xde, 0x19, 0xf4, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x22, 0x07, 0x65, 0x78, 0x61,
        0x6d, 0x70, 0x6c, 0x65, 0x7a, 0x05, 0x08, 0x91, 0x0c, 0x10, 0x01, 0x82, 0x01, 0x11, 0x00,
        0x7f, 0x80, 0x01, 0x9f, 0x8d, 0x06, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0x01, 0xe2, 0x12, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00, 0xc0,
        0xbf, 0xfa, 0xff, 0xff, 0xff, 0x0f, 0x02, 0x80, 0x01,
    ];
    let mut buf = [0; 128];
    let mut w = Writer::new(&mut buf);
    w.int(1, -5).unwrap();
    w.fixed32(2, 0xdead_beef).unwrap();
    w.fixed64(3, (-12i64).cast_unsigned()).unwrap();
    w.text(4, "example").unwrap();
    w.message(15, |nested| {
        nested.sint(1, -777)?;
        nested.boolean(2, true)
    })
    .unwrap();
    let events = [0, 127, 128, 99_999, u64::MAX];
    w.packed_varints(16, &events).unwrap();
    let floats = [0, 0x3f80_0000, 0xbfc0_0000];
    w.packed_fixed32(300, &floats).unwrap();
    w.bytes(MAX_FIELD, &[0x80, 1]).unwrap();
    assert_eq!(fixture, w.finish());
    let m = Message::parse(&fixture).unwrap();
    assert_eq!(m.required(1).unwrap().int32(), Ok(-5));
    assert_eq!(m.required(2).unwrap().fixed32(), Ok(0xdead_beef));
    assert_eq!(m.required(3).unwrap().fixed64().unwrap().cast_signed(), -12);
    assert_eq!(m.required(4).unwrap().text(), Ok("example"));
    let nested = m.required(15).unwrap().message().unwrap();
    assert_eq!(nested.required(1).unwrap().sint32(), Ok(-777));
    assert_eq!(nested.required(2).unwrap().boolean(), Ok(true));
    assert_eq!(m.varints(16).collect::<Result<Vec<_>>>().unwrap(), events);
    assert_eq!(m.fixed32s(300).collect::<Result<Vec<_>>>().unwrap(), floats);
    assert_eq!(m.required(MAX_FIELD).unwrap().bytes(), Ok(&[0x80, 1][..]));
}
#[test]
fn invalid_varints_and_fields() {
    for n in 0..10 {
        assert_eq!(varint(&[0x80; 10][..n]), Err(Error::Truncated));
    }
    assert_eq!(varint(&[0x80; 10]), Err(Error::Overflow));
    let mut large = [0xff; 10];
    large[9] = 2;
    assert_eq!(varint(&large), Err(Error::Overflow));
    large[9] = 1;
    assert_eq!(varint(&large), Ok((u64::MAX, 10)));
    assert_eq!(varint(&[0x81, 0]), Ok((1, 2)));
    for (packet, error) in [
        (&[0][..], Error::Number),
        (&[0x80, 0x80, 0x80, 0x80, 0x10], Error::Number),
        (&[11], Error::Group),
        (&[12], Error::Group),
        (&[14], Error::Wire),
        (&[15], Error::Wire),
        (&[13, 0], Error::Truncated),
        (&[9, 0], Error::Truncated),
        (&[8], Error::Truncated),
        (&[10, 2, 0], Error::Truncated),
        (&[10, 0x80, 0x80, 0x80, 0x80, 8], Error::Length),
    ] {
        assert_eq!(Message::parse(packet), Err(error));
        let mut decoder = Decoder::new(packet);
        assert_eq!(decoder.next(), Some(Err(error)));
        assert_eq!(decoder.remaining().len(), 0);
        assert!(decoder.next().is_none());
    }
}
#[test]
fn singular_and_ordered_fields() {
    let data = [8, 150, 1, 0x12, 3, b'a', 0, b'b', 8, 2];
    let msg = Message::parse(&data).unwrap();
    assert_eq!(msg.get(1), Some(Value::Varint(2)));
    assert_eq!(msg.unique(1), Err(Error::Duplicate(1)));
    assert_eq!(msg.unique(2).unwrap().unwrap().text(), Ok("a\0b"));
    assert_eq!(msg.required(3), Err(Error::Missing(3)));
    let mut copy = [0; 32];
    let mut w = Writer::new(&mut copy);
    for field in msg.fields() {
        w.field(field.number, field.value).unwrap();
    }
    assert_eq!(w.bytes_written(), data);
    w.append(msg).unwrap();
    assert_eq!(w.finish(), data.repeat(2));
    assert_eq!(Value::Varint(2).boolean(), Err(Error::Boolean));
    assert_eq!(Value::Bytes(&[255]).text(), Err(Error::Text));
    assert_eq!(Value::Varint(u64::MAX).uint32(), Err(Error::Overflow));
    assert_eq!(Value::Varint(1 << 40).int32(), Err(Error::Overflow));
    assert_eq!(Value::Varint(u64::from(u32::MAX)).int32(), Ok(-1));
    assert_eq!(Value::Fixed64(1).fixed32(), Err(Error::Type));
}
#[test]
fn mixed_packed_and_unpacked() {
    let mut bytes = [0; 96];
    let mut writer = Writer::new(&mut bytes);
    writer.fixed64(1, 2).unwrap();
    writer.packed_fixed64(1, &[]).unwrap();
    writer.packed_fixed64(1, &[3, 4]).unwrap();
    writer.text(9, "unknown").unwrap();
    writer.fixed64(1, 5).unwrap();
    writer.bytes(1, &[0; 7]).unwrap();
    writer.fixed64(1, 6).unwrap();
    let message = Message::parse(writer.finish()).unwrap();
    let items = message.fixed64s(1).collect::<Vec<_>>();
    assert_eq!(items, [Ok(2), Ok(3), Ok(4), Ok(5), Err(Error::Truncated)]);
    assert_eq!(
        message.numbers(1, Numeric::Varint).next(),
        Some(Err(Error::Type))
    );
    let partial = Message::parse(&[10, 1, 0x80, 8, 0]).unwrap();
    let mut values = partial.varints(1);
    assert_eq!(values.next(), Some(Err(Error::Truncated)));
    assert!(values.next().is_none());
}
#[test]
fn nested_fields_commit_only_on_success() {
    for n in [0, 1, 126, 127, 128, 129, 256, 16_383, 16_384] {
        let payload = vec![8; n];
        let expected = varint_len(n as u64) + n + 1;
        let total = 2 + 2 + varint_len(expected as u64) + expected;
        for available in [total - 1, total, total + 2] {
            let mut buf = vec![0x66; available];
            let mut w = Writer::new(&mut buf);
            w.uint(2, 3).unwrap();
            let status = w.message(16, |item| item.bytes(1, &payload));
            if available < total {
                assert_eq!(status, Err(Error::Capacity));
                assert_eq!(w.bytes_written(), [16, 3]);
                continue;
            }
            status.unwrap();
            assert_eq!(w.len(), total);
            let current = w.len();
            let expected_error = if available == total {
                Error::Capacity
            } else {
                Error::Text
            };
            assert_eq!(w.message(1, |_| Err(Error::Text)), Err(expected_error));
            assert_eq!(w.len(), current);
            let child = Message::parse(w.finish())
                .unwrap()
                .required(16)
                .unwrap()
                .message()
                .unwrap();
            assert_eq!(child.required(1).unwrap().bytes().unwrap(), payload);
        }
    }
}
#[test]
fn invalid_keys_capacity_and_clear() {
    let mut bytes = [0; 2];
    let mut w = Writer::new(&mut bytes);
    for n in [0, MAX_FIELD + 1, u32::MAX] {
        assert_eq!(w.uint(n, 1), Err(Error::Number));
    }
    assert!(w.is_empty());
    assert_eq!(w.remaining(), 2);
    assert_eq!(w.uint(1, 128), Err(Error::Capacity));
    assert!(w.is_empty());
    w.uint(1, 1).unwrap();
    assert_eq!(w.remaining(), 0);
    assert_eq!(w.text(1, "x"), Err(Error::Capacity));
    assert_eq!(w.bytes_written(), [8, 1]);
    w.clear();
    assert_eq!(w.len(), 0);
}
proptest! {
 #[test]
 fn complete_integer_domain(value in any::<u64>()){
 let mut bytes=[0;10];let size=encode_varint(&mut bytes,value).unwrap();
 prop_assert_eq!(size,varint_len(value));prop_assert_eq!(varint(&bytes),Ok((value,size)));
 prop_assert_eq!(encode_varint(&mut bytes[..size-1],value),Err(Error::Capacity));
 prop_assert_eq!(unzigzag(zigzag(value.cast_signed())),value.cast_signed());
 }
 #[test]
 fn arbitrary_pack(values in proptest::collection::vec(any::<u64>(),0..36),field in 1u32..=MAX_FIELD){
 let mut bytes=[0;512];let mut writer=Writer::new(&mut bytes);
 writer.packed_varints(field,&values).unwrap();
 let msg=Message::parse(writer.finish()).unwrap();
 prop_assert_eq!(msg.varints(field).collect::<Result<Vec<_>>>().unwrap(),values);
 }
 #[test]
 fn arbitrary_input_terminates(bytes in proptest::collection::vec(any::<u8>(),0..128)){
 let decoder=Decoder::new(&bytes);prop_assert!(decoder.count()<=bytes.len());
 if let Ok(msg)=Message::parse(&bytes){
 prop_assert!(msg.fields().count()<=bytes.len());
 for kind in [Numeric::Varint,Numeric::Fixed32,Numeric::Fixed64]{
 prop_assert!(msg.numbers(1,kind).count()<=bytes.len());
 }
 }
 }
}
