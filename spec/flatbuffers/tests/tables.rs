//! Offset lists staged inside the output buffer.
use flatbuffers::{Builder, Error, Field, Table};
use proptest::prelude::*;

fn encode(buf: &mut [u8], values: &[u64]) -> flatbuffers::Result<usize> {
    let mut b = Builder::new(buf);
    let before = b.text("test")?;
    let tables = b.tables(values, |child, value| {
        let payload = child.bytes(&value.to_be_bytes())?;
        child.table(&[Field::U64(*value), payload.into()])
    })?;
    let root = b.table(&[before.into(), tables.into()])?;
    b.finish_into(root)
}
#[test]
fn tight_fit_and_rollback() {
    let values = [7, 13, 21, 34, 55];
    let mut large = [0x99; 512];
    let n = encode(&mut large, &values).unwrap();
    let mut small = vec![0x66; n];
    assert_eq!(encode(&mut small, &values), Ok(n));
    assert_eq!(small, &large[..n]);
    for capacity in 0..n {
        assert!(encode(&mut small[..capacity], &values).is_err());
    }
    let mut writer = Builder::new(&mut small);
    let text = writer.text("keep me").unwrap();
    let used = writer.used();
    let result = writer.tables(&values, |child, n| {
        if *n > 30 {
            Err(Error::Missing)
        } else {
            child.table(&[Field::U64(*n)])
        }
    });
    assert_eq!(result, Err(Error::Missing));
    assert_eq!(writer.used(), used);
    let root = writer.table(&[text.into()]).unwrap();
    let t = Table::root(writer.finish(root).unwrap()).unwrap();
    assert_eq!(t.text(0), Ok(Some("keep me")));
}
proptest! {
 #[test]
 fn order_and_alignment(values in proptest::collection::vec(any::<u64>(),0..20)){
 let mut buffer=[0;2048];
 let n=encode(&mut buffer,&values).unwrap();
 let root=Table::root(&buffer[..n]).unwrap();
 prop_assert_eq!(root.text(0),Ok(Some("test")));
 let entries=root.tables(1).unwrap().unwrap();
 prop_assert_eq!(entries.len(),values.len());
 for (expected,item) in values.into_iter().zip(entries.iter()){
 let child=item.unwrap();
 prop_assert_eq!(child.get(0),Ok(Some(expected)));
 let bytes=expected.to_be_bytes();prop_assert_eq!(child.required_bytes(1).unwrap(),&bytes);
 }
 }
}
