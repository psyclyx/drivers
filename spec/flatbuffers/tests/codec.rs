//! Independent C++ reference vectors, packed fields and framing.
use flatbuffers::{Align, Builder, Error, Field as F, Frame, Offset, Result, Scalar, Table};
use proptest::prelude::*;
const HEADER: Frame = Frame {
    identifier: Some(*b"TEST"),
    size_prefixed: true,
};
#[test]
fn cpp_shared_vtable_after_object() {
    // Produced using the AOSP CHRE FlatBufferBuilder. One table has a
    // negative displacement to a shared vtable after the object.
    let bytes = [
        96, 0, 0, 0, 16, 0, 0, 0, 84, 69, 83, 84, 8, 0, 12, 0, 8, 0, 4, 0, 8, 0, 0, 0, 8, 0, 0, 0,
        16, 0, 0, 0, 5, 0, 0, 0, 104, 101, 108, 108, 111, 0, 0, 0, 3, 0, 0, 0, 44, 0, 0, 0, 24, 0,
        0, 0, 4, 0, 0, 0, 246, 255, 255, 255, 8, 0, 0, 0, 0, 0, 6, 0, 10, 0, 4, 0, 6, 0, 0, 0, 9,
        0, 0, 0, 0, 0, 6, 0, 8, 0, 4, 0, 6, 0, 0, 0, 7, 0, 0, 0,
    ];
    let root = Table::open(&bytes, HEADER).unwrap();
    assert_eq!(root.text(1), Ok(Some("hello")));
    let tables = root.tables(0).unwrap().unwrap();
    assert_eq!(tables.len(), 3);
    let values = tables
        .iter()
        .map(|t| t.unwrap().scalar(0, 0_u32).unwrap())
        .collect::<Vec<_>>();
    assert_eq!(values, [7, 9, 8]);
    assert_eq!(tables.get(3).unwrap_err(), Error::Index);
    assert_eq!(
        Table::open(
            &bytes,
            Frame {
                identifier: Some(*b"DATA"),
                ..HEADER
            }
        )
        .unwrap_err(),
        Error::Identifier
    );
    assert_eq!(
        Table::open(&bytes[..bytes.len() - 1], HEADER).unwrap_err(),
        Error::Length
    );
}
fn packet(b: &mut Builder<'_>) -> Result<Offset> {
    let value = b.bytes(&[0x14, 0x88, 0x23, 0x41, 0x19])?;
    let child = b.table(&[
        F::U64(0x1234_5678_ddee_ff11),
        F::U32(0x8877_6655),
        F::U16(21),
        value.into(),
        F::U32(3),
        F::U32(5),
        F::Bool(true),
        F::Bool(true),
        F::U32(21),
    ])?;
    b.table(&[
        F::U8(1),
        child.into(),
        F::Inline(Align::Two, &22_u16.to_le_bytes()),
    ])
}
fn check_packet(bytes: &[u8]) {
    let root = Table::root(bytes).unwrap();
    assert_eq!(root.slots(), 3);
    assert_eq!(root.get::<u8>(0), Ok(Some(1)));
    assert_eq!(root.inline(2, 2, Align::Two), Ok(Some(&[22, 0][..])));
    let child = root.required_table(1).unwrap();
    assert_eq!(child.get::<u64>(0), Ok(Some(0x1234_5678_ddee_ff11)));
    assert_eq!(child.scalar(1, 0_u32), Ok(0x8877_6655));
    assert_eq!(child.scalar(2, 0_u16), Ok(21));
    assert_eq!(
        child.required_bytes(3),
        Ok(&[0x14, 0x88, 0x23, 0x41, 0x19][..])
    );
    assert_eq!(child.scalar(4, 0_u32), Ok(3));
    assert_eq!(child.scalar(5, 0_u32), Ok(5));
    assert_eq!(child.scalar(6, false), Ok(true));
    assert_eq!(child.scalar(7, false), Ok(true));
    assert_eq!(child.scalar(8, 0_u32), Ok(21));
}
#[test]
fn independent_cpp_and_rust_encoders() {
    let cpp = [
        16, 0, 0, 0, 0, 0, 10, 0, 14, 0, 7, 0, 8, 0, 12, 0, 10, 0, 0, 0, 0, 0, 0, 1, 28, 0, 0, 0,
        22, 0, 22, 0, 40, 0, 28, 0, 8, 0, 6, 0, 12, 0, 16, 0, 20, 0, 4, 0, 5, 0, 24, 0, 22, 0, 0,
        0, 1, 1, 21, 0, 85, 102, 119, 136, 28, 0, 0, 0, 3, 0, 0, 0, 5, 0, 0, 0, 21, 0, 0, 0, 17,
        255, 238, 221, 120, 86, 52, 18, 0, 0, 0, 0, 5, 0, 0, 0, 20, 136, 35, 65, 25, 0, 0, 0,
    ];
    check_packet(&cpp);
    let mut out = [0x55; 247];
    let mut builder = Builder::new(&mut out);
    let root = packet(&mut builder).unwrap();
    let bytes = builder.finish(root).unwrap();
    check_packet(bytes);
    // The AOSP generated VerifyMessageContainerBuffer also accepts
    // this alternate layout and recovers the same message fields.
    assert_eq!(
        bytes,
        [
            20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 10, 0, 14, 0, 4, 0, 8, 0, 12, 0, 10, 0, 0, 0, 1, 0, 0,
            0, 28, 0, 0, 0, 22, 0, 22, 0, 44, 0, 8, 0, 16, 0, 20, 0, 24, 0, 28, 0, 32, 0, 36, 0,
            37, 0, 40, 0, 22, 0, 0, 0, 0, 0, 0, 0, 17, 255, 238, 221, 120, 86, 52, 18, 85, 102,
            119, 136, 21, 0, 0, 0, 20, 0, 0, 0, 3, 0, 0, 0, 5, 0, 0, 0, 1, 1, 0, 0, 21, 0, 0, 0, 5,
            0, 0, 0, 20, 136, 35, 65, 25, 0, 0, 0
        ]
    );
}
#[test]
fn signed_fields_defaults_and_scalars() {
    let mut bytes = [0xdd; 160];
    let mut b = Builder::new(&mut bytes);
    let root = b
        .table(&[
            F::I8(-3),
            F::Absent,
            F::I16(-1003),
            F::I32(i32::MIN),
            F::Bool(false),
            F::I64(-1111),
            F::U32(0).when(false),
        ])
        .unwrap();
    let n = b.finish_into(root).unwrap();
    let t = Table::root(&bytes[..n]).unwrap();
    assert_eq!(t.slots(), 6);
    assert!(t.has(0).unwrap());
    assert!(!t.has(1).unwrap());
    assert_eq!(t.get::<i8>(0), Ok(Some(-3)));
    assert_eq!(t.scalar(1, 19_u64), Ok(19));
    assert_eq!(t.scalar(2, 0_i16), Ok(-1003));
    assert_eq!(t.scalar(3, 0_i32), Ok(i32::MIN));
    assert_eq!(t.scalar(4, true), Ok(false));
    assert_eq!(t.scalar(5, 0_i64), Ok(-1111));
    assert_eq!(t.get::<u32>(6), Ok(None));
    assert!(t.get::<bool>(0).is_err());
    assert!(t.get::<u64>(0).is_err());
    assert_eq!(t.required_bytes(1), Err(Error::Missing));
    assert_eq!(bool::decode(&[2]), Err(Error::Boolean));
    assert_eq!(12_i64.encode(&mut [0; 7]), Err(Error::Length));
}
#[test]
fn vectors_strings_and_nested_messages() {
    let mut out = [0xa5; 512];
    let mut b = Builder::new(&mut out);
    let text = b.text("µs").unwrap();
    let nested = b
        .nested(|b| {
            let body = b.nested(|b| b.table(&[F::I64(-32)]))?;
            b.table(&[F::U32(12), body.into()])
        })
        .unwrap();
    let values = b.vector(&[0_u64, u64::MAX, 42]).unwrap();
    let flags = b.vector(&[true, false, true]).unwrap();
    let structs = b
        .structures(&[1, 2, 3, 4, 5, 6, 7, 8], 4, Align::Two)
        .unwrap();
    let empty = b.vector::<u64>(&[]).unwrap();
    let array = b
        .fill(3, |buf| {
            buf.copy_from_slice(b"xyz");
            Ok(())
        })
        .unwrap();
    let root = b
        .table(&[
            text.into(),
            nested.into(),
            values.into(),
            flags.into(),
            structs.into(),
            empty.into(),
            array.into(),
        ])
        .unwrap();
    let bytes = b.finish_frame(root, HEADER).unwrap();
    assert_eq!(bytes.len() % 8, 0);
    let t = Table::open(bytes, HEADER).unwrap();
    assert_eq!(t.text(0), Ok(Some("µs")));
    let child = t.nested(1).unwrap().unwrap();
    assert_eq!(child.scalar(0, 0_u32), Ok(12));
    assert_eq!(child.nested(1).unwrap().unwrap().scalar(0, 0_i64), Ok(-32));
    let numbers = t.vector::<u64>(2).unwrap().unwrap();
    assert_eq!(numbers.len(), 3);
    assert_eq!(numbers.get(1), Ok(u64::MAX));
    assert_eq!(numbers.get(3), Err(Error::Index));
    let booleans = t
        .vector::<bool>(3)
        .unwrap()
        .unwrap()
        .iter()
        .collect::<Result<Vec<_>>>()
        .unwrap();
    assert_eq!(booleans, [true, false, true]);
    assert_eq!(
        t.structures(4, 4, Align::Two).unwrap().unwrap(),
        [1, 2, 3, 4, 5, 6, 7, 8]
    );
    assert!(t.vector::<u64>(5).unwrap().unwrap().is_empty());
    assert_eq!(t.bytes(6).unwrap().unwrap(), b"xyz");
}
#[test]
fn shared_targets_and_offset_arrays() {
    let mut bytes = [0; 256];
    let mut b = Builder::new(&mut bytes);
    let a = b.table(&[F::U8(4)]).unwrap();
    let z = b.table(&[]).unwrap();
    let list = b.offsets(&[a, z, a]).unwrap();
    let root = b.table(&[list.into(), a.into(), None.into()]).unwrap();
    let t = Table::root(b.finish(root).unwrap()).unwrap();
    let list = t.tables(0).unwrap().unwrap();
    assert_eq!(list.get(1).unwrap().size(), 4);
    assert_eq!(list.get(1).unwrap().slots(), 0);
    assert_eq!(list.get(2).unwrap().scalar(0, 0_u8), Ok(4));
    assert_eq!(t.required_table(1).unwrap().scalar(0, 0_u8), Ok(4));
    assert_eq!(t.required_table(2).unwrap_err(), Error::Missing);
}
#[test]
fn malformed_fields_and_transactional_capacity() {
    let mut out = [0; 72];
    let mut b = Builder::new(&mut out);
    let first = b.bytes(b"first").unwrap();
    let initial = b.used();
    assert_eq!(b.fill(8, |_| Err(Error::Missing)), Err(Error::Missing));
    assert_eq!(b.used(), initial);
    assert_eq!(
        b.nested(|b| b.table(&[F::U64(0); 10])),
        Err(Error::Capacity)
    );
    assert_eq!(b.used(), initial);
    assert_eq!(b.structures(&[0; 7], 4, Align::Four), Err(Error::Alignment));
    assert_eq!(
        b.table(&[F::Inline(Align::Two, &[1])]),
        Err(Error::Alignment)
    );
    assert_eq!(b.fill(usize::MAX, |_| Ok(())), Err(Error::Length));
    let root = b.table(&[first.into()]).unwrap();
    let t = Table::root(b.finish(root).unwrap()).unwrap();
    assert_eq!(t.required_bytes(0).unwrap(), b"first");
    let mut storage = [0; 64];
    let mut other = Builder::new(&mut storage);
    assert_eq!(other.offsets(&[first]), Err(Error::Offset));
    let tag = other.table(&[]).unwrap();
    other.clear();
    assert_eq!(other.table(&[tag.into()]), Err(Error::Offset));
    let root = other.table(&[F::U32(0)]).unwrap();
    let t = Table::root(other.finish(root).unwrap()).unwrap();
    assert_eq!(t.bytes(0), Err(Error::Offset));
    assert_eq!(t.inline(0, 0, Align::One), Err(Error::Alignment));
    assert_eq!(t.structures(0, 3, Align::Four), Err(Error::Alignment));
}
#[test]
fn wire_length_and_boolean_failures() {
    let mut out = [0; 96];
    let mut b = Builder::new(&mut out);
    let vector = b.bytes(&[1, 0, 2]).unwrap();
    let root = b.table(&[vector.into()]).unwrap();
    let n = b.finish_into(root).unwrap();
    let t = Table::root(&out[..n]).unwrap();
    assert_eq!(
        t.vector::<bool>(0).unwrap().unwrap().get(2),
        Err(Error::Boolean)
    );
    out[n - 1] = 1;
    let t = Table::root(&out[..n]).unwrap();
    assert_eq!(t.text(0), Err(Error::Text));
    out[n - 8..n - 4].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(Table::root(&out[..n]).unwrap().vector::<u64>(0).is_err());
}
proptest! {
    #[test]
    fn bounded_embedded_vectors(input in prop::collection::vec(any::<i64>(),0..32),size in 0_usize..360){
        let mut out=vec![0xa5;size];
        let mut b=Builder::new(&mut out);
        let result=b.vector(&input).and_then(|v|b.table(&[v.into()])).and_then(|root|b.finish(root));
        match result{
            Ok(bytes)=>{
                prop_assert_eq!(bytes.len()%8,0);
                let v=Table::root(bytes).unwrap().vector::<i64>(0).unwrap().unwrap();
                prop_assert_eq!(v.iter().collect::<Result<Vec<_>>>().unwrap(),input);
            }
            Err(e)=>prop_assert_eq!(e,Error::Capacity),
        }
    }
    #[test]
    fn random_packets_and_corruptions(mut input in prop::collection::vec(any::<u8>(),0..180),slot in any::<u16>(),index in any::<usize>(),at in any::<usize>(),value in any::<u8>()){
        let mut buf=[0;168];let mut b=Builder::new(&mut buf);let root=packet(&mut b).unwrap();
        let bytes=b.finish(root).unwrap().to_vec();
        for varied in [&mut input,&mut bytes.clone()]{
            if !varied.is_empty(){let i=at%varied.len();varied[i]=value;}
            if let Ok(t)=Table::root(varied){
                for field in [slot,0,1,2]{
                    let _=t.get::<u64>(field);
                    let _=t.get::<bool>(field);
                    let _=t.text(field);
                    let _=t.nested(field);
                    let _=t.table(field);
                    let _=t.structures(field,index,Align::One);
                    if let Ok(Some(v))=t.vector::<u64>(field){let _=v.get(index);}
                    if let Ok(Some(v))=t.tables(field){let _=v.get(index);}
                }
            }
        }
    }
}
