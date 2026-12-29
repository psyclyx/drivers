//! Synthetic program tables, malformed extent boundaries and relocation.
use core::ops::Range;
use mdt::{
    Class, Error, Image, PAGE, PT_LOAD, RELOCATABLE, Relocation, Segment, Storage, TYPE_HASH,
};
use proptest::prelude::*;
fn put(data: &mut [u8], range: Range<usize>, v: u64) {
    let bytes = v.to_le_bytes();
    data[range.clone()].copy_from_slice(&bytes[..range.len()]);
}
fn header(class: Class, n: u16) -> Vec<u8> {
    let (size, stride, base, table, entry) = match class {
        Class::Elf32 => (52, 32, 40, 28..32, 24..28),
        Class::Elf64 => (64, 56, 52, 32..40, 24..32),
    };
    let mut bytes = vec![0u8; size + 12 + usize::from(n) * stride];
    bytes[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    bytes[4] = if class == Class::Elf32 { 1 } else { 2 };
    bytes[18] = 164;
    bytes[20] = 1;
    put(&mut bytes, entry, 0x2_0002);
    put(&mut bytes, table, (size + 12) as u64);
    put(&mut bytes, base..base + 2, size as u64);
    put(&mut bytes, base + 2..base + 4, stride as u64);
    put(&mut bytes, base + 4..base + 6, u64::from(n));
    bytes
}
fn record(
    image: &mut [u8],
    index: usize,
    kind: u32,
    flags: u32,
    present: u64,
    size: u64,
    address: u64,
) {
    let (start, stride, fields) = if image[4] == 1 {
        (
            64,
            32,
            [4..8, 8..12, 12..16, 16..20, 20..24, 24..28, 28..32],
        )
    } else {
        (
            76,
            56,
            [8..16, 16..24, 24..32, 32..40, 40..48, 4..8, 48..56],
        )
    };
    let dst = &mut image[start + stride * index..][..stride];
    put(dst, 0..4, u64::from(kind));
    let offset = if index == 0 {
        0
    } else {
        0x2000 * (index as u64)
    };
    for (field, value) in fields.into_iter().zip([
        offset,
        address,
        address,
        present,
        size,
        u64::from(flags),
        PAGE,
    ]) {
        put(dst, field, value);
    }
}
fn paired(class: Class) -> Vec<u8> {
    let mut bytes = header(class, 4);
    let n = bytes.len() as u64;
    record(&mut bytes, 0, 0, 0, n, 0, 0);
    record(&mut bytes, 1, 0, TYPE_HASH, 4, 0, 0);
    record(&mut bytes, 2, PT_LOAD, 0, 3, 5, 0x3_0000);
    record(&mut bytes, 3, PT_LOAD, RELOCATABLE, 2, 2, 0x2_0000);
    bytes
}
const PARTS: [Option<&[u8]>; 4] = [None, Some(b"sign"), Some(b"abc"), Some(b"de")];
#[test]
fn parse_relocate_sort_and_zero_fill() {
    for class in [Class::Elf32, Class::Elf64] {
        let bytes = paired(class);
        let image = Image::parse(&bytes).unwrap();
        assert_eq!(image.header().class, class);
        assert_eq!(image.header().machine, 164);
        assert_eq!(image.programs().len(), 4);
        assert_eq!(image.loads().count(), 2);
        assert!(image.program(4).is_none());
        assert!(image.split());
        image.check_sections().unwrap();
        let layout = image.layout(Relocation::Together).unwrap();
        assert!(layout.relocatable());
        assert_eq!(layout.origin(), 0x2_0000);
        assert_eq!(layout.size(), 0x1_1000);
        assert_eq!(layout.allocation(), Ok(layout.size()));
        let mut scratch = [Segment::EMPTY; 3];
        let plan = layout
            .place(Storage::Split(&PARTS), Some(1 << 34), &mut scratch)
            .unwrap();
        let segments = plan.segments();
        assert_eq!(segments.len(), 2);
        let a = segments[0];
        let b = segments[1];
        assert_eq!(
            (a.index(), a.address(), a.bytes(), a.zeros()),
            (3, 1 << 34, b"de".as_slice(), 0)
        );
        assert_eq!(
            (b.index(), b.address(), b.bytes(), b.zeros()),
            (2, (1 << 34) + 0x1_0000, b"abc".as_slice(), 2)
        );
        assert_eq!(b.size(), 5);
        assert!(a.primary() && b.primary());
        assert_eq!(plan.entry(), None);
        let meta = plan.metadata().unwrap();
        assert_eq!(meta.header(), bytes);
        assert_eq!(meta.hash(), b"sign");
        let mut dst = vec![0xff; meta.size() - 1];
        assert_eq!(meta.encode(&mut dst), Err(Error::Storage));
        assert!(dst.iter().all(|v| *v == 0xff));
        dst.push(0);
        assert_eq!(meta.encode(&mut dst), Ok(bytes.len() + 4));
        assert_eq!(dst, [bytes, b"sign".to_vec()].concat());
    }
}
#[test]
fn individual_relocation_and_entry() {
    let mut bytes = paired(Class::Elf32);
    record(&mut bytes, 3, PT_LOAD, RELOCATABLE, 2, 4, 0x2_0000);
    let layout = Image::parse(&bytes)
        .unwrap()
        .layout(Relocation::Individual)
        .unwrap();
    assert_eq!(layout.size(), PAGE);
    let mut scratch = [Segment::EMPTY; 2];
    let plan = layout
        .place(Storage::Split(&PARTS), Some(0x8_0000), &mut scratch)
        .unwrap();
    assert_eq!(plan.entry(), Some(0x8_0002));
    assert_eq!(plan.base(), 0x8_0000);
    assert!(!plan.segments()[0].primary());
    assert_eq!(plan.segments()[0].address(), 0x3_0000);
    assert!(plan.segments()[1].primary());
    assert!(matches!(
        layout.place(Storage::Split(&PARTS), Some(0x3_0000), &mut scratch),
        Err(Error::Overlap(_))
    ));
}
#[test]
fn packed_mdt_hash_and_external_payloads() {
    let mut bytes = paired(Class::Elf32);
    bytes.extend_from_slice(b"hash");
    let image = Image::parse(&bytes).unwrap();
    let mut parts = PARTS;
    parts[1] = None;
    let packed = image.metadata(Storage::Split(&parts)).unwrap();
    assert_eq!(packed.hash(), b"hash");
    assert_eq!(packed.size(), bytes.len());
    assert_eq!(
        image.metadata(Storage::Split(&PARTS)).unwrap().hash(),
        b"sign"
    );
    assert!(matches!(
        image.layout(Relocation::Together).unwrap().place(
            Storage::Embedded,
            Some(0),
            &mut [Segment::EMPTY; 2]
        ),
        Err(Error::Part(2))
    ));
}
#[test]
fn embedded_hash_and_data() {
    let mut bytes = paired(Class::Elf64);
    bytes.resize(0x6002, 0);
    bytes[0x2000..0x2004].copy_from_slice(b"auth");
    bytes[0x4000..0x4003].copy_from_slice(b"xyz");
    bytes[0x6000..].copy_from_slice(b"ok");
    let image = Image::parse(&bytes).unwrap();
    assert!(!image.split());
    let mut scratch = [Segment::EMPTY; 2];
    let plan = image
        .layout(Relocation::Together)
        .unwrap()
        .place(Storage::Embedded, Some(0), &mut scratch)
        .unwrap();
    assert_eq!(plan.metadata().unwrap().hash(), b"auth");
    assert_eq!(plan.segments()[0].bytes(), b"ok");
    assert_eq!(plan.segments()[1].bytes(), b"xyz");
}
#[test]
fn bss_only_does_not_require_a_file() {
    let mut bytes = header(Class::Elf32, 3);
    record(&mut bytes, 0, PT_LOAD, 0, 0, 0x1000, 0x4000);
    record(&mut bytes, 1, PT_LOAD, TYPE_HASH, 9, 2, 0);
    record(&mut bytes, 2, PT_LOAD, 0, 0, 0, 0);
    let image = Image::parse(&bytes).unwrap();
    assert_eq!(image.loads().count(), 1);
    let layout = image.layout(Relocation::Together).unwrap();
    assert!(!layout.relocatable());
    let mut scratch = [Segment::EMPTY];
    let plan = layout
        .place(Storage::Split(&[]), None, &mut scratch)
        .unwrap();
    assert_eq!(plan.segments()[0].zeros(), 4096);
    assert_eq!(plan.metadata(), Err(Error::Metadata));
    assert!(matches!(
        layout.place(Storage::Split(&[]), Some(0), &mut scratch),
        Err(Error::Relocation)
    ));
}
#[test]
fn invalid_input_never_produces_a_partial_plan() {
    let bytes = paired(Class::Elf64);
    let layout = Image::parse(&bytes)
        .unwrap()
        .layout(Relocation::Together)
        .unwrap();
    for relocate in [None, Some(1)] {
        assert!(matches!(
            layout.place(Storage::Split(&PARTS), relocate, &mut [Segment::EMPTY; 2]),
            Err(Error::Relocation)
        ));
    }
    assert!(matches!(
        layout.place(Storage::Split(&PARTS), Some(0), &mut [Segment::EMPTY]),
        Err(Error::Storage)
    ));
    for part in [None, Some(b"x".as_slice()), Some(b"oversize".as_slice())] {
        let mut parts = PARTS;
        parts[3] = part;
        assert!(matches!(
            layout.place(Storage::Split(&parts), Some(0), &mut [Segment::EMPTY; 2]),
            Err(Error::Part(3))
        ));
    }
    assert!(matches!(
        layout.place(
            Storage::Split(&PARTS),
            Some(!(PAGE - 1)),
            &mut [Segment::EMPTY; 2]
        ),
        Err(Error::Overflow)
    ));
}
#[test]
fn metadata_requires_complete_table_and_one_hash() {
    let base = paired(Class::Elf32);
    for length in [0, 52, base.len() as u64 - 1, base.len() as u64 + 1] {
        let mut bytes = base.clone();
        record(&mut bytes, 0, 0, 0, length, 0, 0);
        assert_eq!(
            Image::parse(&bytes)
                .unwrap()
                .metadata(Storage::Split(&PARTS)),
            Err(Error::Metadata)
        );
    }
    let mut bytes = base;
    record(&mut bytes, 2, 0, TYPE_HASH, 1, 0, 0);
    assert_eq!(
        Image::parse(&bytes)
            .unwrap()
            .metadata(Storage::Split(&PARTS)),
        Err(Error::Metadata)
    );
}
#[test]
fn hash_record_of_any_type() {
    for class in [Class::Elf32, Class::Elf64] {
        let mut bytes = paired(class);
        record(&mut bytes, 1, PT_LOAD, TYPE_HASH, 4, 0, 0);
        let image = Image::parse(&bytes).unwrap();
        let metadata = image.metadata(Storage::Split(&PARTS)).unwrap();
        assert_eq!(metadata.hash(), b"sign");
        assert_eq!(image.loads().count(), 2);
    }
}
#[test]
fn empty_record_at_the_end_is_not_a_split_file() {
    for class in [Class::Elf32, Class::Elf64] {
        let mut bytes = paired(class);
        bytes.resize(0x6002, 0);
        assert!(!Image::parse(&bytes).unwrap().split());
        // The last record is at 0x6000.
        record(&mut bytes, 3, PT_LOAD, 0, 0, 8, 0x4_0000);
        bytes.truncate(0x5000);
        assert!(!Image::parse(&bytes).unwrap().split());
        record(&mut bytes, 3, PT_LOAD, 0, 1, 8, 0x4_0000);
        assert!(Image::parse(&bytes).unwrap().split());
    }
}
#[test]
fn bad_elf_and_section_boundaries() {
    let bytes = paired(Class::Elf32);
    for n in 0..bytes.len() {
        assert!(Image::parse(&bytes[..n]).is_err());
    }
    for i in [0, 4, 5, 6, 20, 28, 40, 42, 44] {
        let mut malformed = bytes.clone();
        malformed[i] = 0;
        assert!(Image::parse(&malformed).is_err(), "byte={i}");
    }
    let mut sections = bytes;
    sections[46] = 40;
    sections[48] = 1;
    let start = sections.len() as u64;
    put(&mut sections, 32..36, start);
    assert_eq!(
        Image::parse(&sections).unwrap().check_sections(),
        Err(Error::Sections)
    );
    sections.extend_from_slice(&[0; 40]);
    Image::parse(&sections).unwrap().check_sections().unwrap();
}
#[test]
fn bounds_and_allocation_granularity() {
    let mut bytes = header(Class::Elf64, 1);
    assert!(matches!(
        Image::parse(&bytes).unwrap().layout(Relocation::Together),
        Err(Error::Empty)
    ));
    for (size, flags, expected) in [(4, 0, Error::Segment(0)), (9, 0, Error::Range(0))] {
        record(&mut bytes, 0, PT_LOAD, flags, 8, size, u64::MAX - 8);
        assert_eq!(
            Image::parse(&bytes)
                .unwrap()
                .layout(Relocation::Together)
                .unwrap_err(),
            expected
        );
    }
    record(&mut bytes, 0, PT_LOAD, 0, 1, 7, u64::MAX - 8);
    assert!(matches!(
        Image::parse(&bytes).unwrap().layout(Relocation::Together),
        Err(Error::Overflow)
    ));
    record(&mut bytes, 0, PT_LOAD, 0, 1, 7, 0);
    for (alignment, size) in [
        (3, None),
        (1, Some(4096)),
        (1 << 20, Some(1 << 20)),
        (1 << 22, Some(1 << 22)),
    ] {
        put(&mut bytes, 124..132, alignment);
        assert_eq!(
            Image::parse(&bytes)
                .unwrap()
                .layout(Relocation::Together)
                .and_then(mdt::Layout::allocation)
                .ok(),
            size
        );
    }
}
proptest! {
#[test]
fn malformed_headers_are_bounded(raw in proptest::collection::vec(any::<u8>(),0..512)){
if let Ok(image)=Image::parse(&raw){
prop_assert_eq!(image.programs().count(),usize::from(image.header().programs));
let _=image.layout(Relocation::Individual);
let _=image.metadata(Storage::Embedded);
}
}
#[test]
fn randomized_extents(address:u64,size:u32){
let mut bytes=header(Class::Elf64,1);
record(&mut bytes,0,PT_LOAD,0,0,u64::from(size),address);
let layout=Image::parse(&bytes).unwrap().layout(Relocation::Together);
let high=u128::from(address)+u128::from(size);
let expected=high.div_ceil(u128::from(PAGE))*u128::from(PAGE);
if size==0||expected>u128::from(u64::MAX){prop_assert!(layout.is_err());}
else{let l=layout.unwrap();prop_assert_eq!(u128::from(l.size()),expected-u128::from(address));}
}
#[test]
fn all_program_table_offsets_checked(offset:u64,n:u16){
let mut bytes=header(Class::Elf64,2);
put(&mut bytes,32..40,offset);put(&mut bytes,56..58,u64::from(n));
let expected=n!=0&&offset>=64&&u128::from(offset)+56*u128::from(n)<=bytes.len()as u128;
prop_assert_eq!(Image::parse(&bytes).is_ok(),expected);
}
}
