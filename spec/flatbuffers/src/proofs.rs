//! Offset, vtable, extent and primitive codec invariants.
use crate::{Align, Builder, Error, Field, Frame, Scalar, Table};

#[kani::proof]
fn arbitrary_root() {
    let packet: [u8; 24] = kani::any();
    if let Ok(root) = Table::root(&packet) {
        assert!((4..=24).contains(&root.size()));
        assert!(root.slots() <= 10);
        let slot: u16 = kani::any();
        if let Ok(Some(_)) = root.get::<u32>(slot) {
            assert!((slot as usize) < root.slots() && root.size() >= 8);
        }
    }
}
#[kani::proof]
fn all_signed_vtable_displacements() {
    let delta: i32 = kani::any();
    let mut packet = [0; 20];
    packet[..4].copy_from_slice(&12_u32.to_le_bytes());
    packet[4..8].copy_from_slice(&[4, 0, 4, 0]);
    packet[12..16].copy_from_slice(&delta.to_le_bytes());
    packet[16..].copy_from_slice(&[4, 0, 4, 0]);
    let table = Table::root(&packet);
    assert_eq!(table.is_ok(), delta == 8 || delta == -4);
}
#[kani::proof]
fn forged_vector_count() {
    let mut packet = [0; 32];
    packet[0] = 12;
    packet[4..10].copy_from_slice(&[6, 0, 8, 0, 4, 0]);
    packet[12] = 8;
    packet[16] = 4;
    let count: u32 = kani::any();
    packet[20..24].copy_from_slice(&count.to_le_bytes());
    let t = Table::root(&packet).unwrap();
    let vector = t.vector::<u64>(0);
    assert_eq!(vector.is_ok(), count <= 1);
    if let Ok(Some(v)) = vector {
        let i: usize = kani::any();
        assert_eq!(v.get(i).is_ok(), i < count as usize);
    }
    let width: usize = kani::any();
    if let Ok(Some(raw)) = t.structures(0, width, Align::One) {
        assert!(width > 0 && raw.len() <= 8);
        assert_eq!(raw.len(), count as usize * width);
    }
}
#[kani::proof]
fn strict_boolean() {
    let b: u8 = kani::any();
    match bool::decode(&[b]) {
        Ok(value) => assert_eq!(u8::from(value), b),
        Err(e) => assert!(e == Error::Boolean && b > 1),
    }
}
/// Fields come back as written. Here with all of them there, next with the
/// first one left out.
#[kani::proof]
#[kani::unwind(10)]
fn present_fields() {
    fields_and_omissions(true);
}
#[kani::proof]
#[kani::unwind(10)]
fn omitted_field() {
    fields_and_omissions(false);
}
fn fields_and_omissions(include: bool) {
    let mut out = [0; 48];
    let mut b = Builder::new(&mut out);
    let raw: u16 = kani::any();
    let root = b
        .table(&[Field::U16(raw).when(include), Field::I32(-7)])
        .unwrap();
    let packet = b.finish(root).unwrap();
    let t = Table::root(packet).unwrap();
    assert_eq!(t.get::<u16>(0).unwrap(), include.then_some(raw));
    assert_eq!(t.scalar(1, 0_i32).unwrap(), -7);
    assert_eq!(t.get::<u8>(2).unwrap(), None);
}
/// Packets have whole words and open again, with and without a size.
#[kani::proof]
#[kani::unwind(8)]
fn aligned_prefix_and_identifier() {
    for size_prefixed in [false, true] {
        framed(size_prefixed);
    }
}
fn framed(size_prefixed: bool) {
    let mut bytes = [0; 64];
    let mut b = Builder::new(&mut bytes);
    let value: u64 = kani::any();
    let root = b.table(&[Field::U64(value)]).unwrap();
    let frame = Frame {
        identifier: Some(*b"DATA"),
        size_prefixed,
    };
    let packet = b.finish_frame(root, frame).unwrap();
    assert_eq!(packet.len() % 8, 0);
    let t = Table::open(packet, frame).unwrap();
    assert_eq!(t.get::<u64>(0), Ok(Some(value)));
}
#[kani::proof]
fn oversized_write_does_not_commit() {
    let mut bytes = [0; 16];
    let mut b = Builder::new(&mut bytes);
    let requested: usize = kani::any();
    let result = b.fill(requested, |_| Ok(()));
    assert_eq!(result.is_ok(), requested <= 12);
    if result.is_err() {
        assert_eq!(b.used(), 0);
    }
}

#[kani::proof]
#[kani::unwind(2)]
fn oversize_offset_arrays_do_not_call_builder() {
    let count: usize = kani::any();
    kani::assume(count > 4);
    let mut buffer = [0; 16];
    let mut writer = Builder::new(&mut buffer);
    let outcome = writer.tables_with(count, |_, _| panic!());
    assert!(matches!(outcome, Err(Error::Capacity | Error::Length)));
    assert_eq!(writer.used(), 0);
}
