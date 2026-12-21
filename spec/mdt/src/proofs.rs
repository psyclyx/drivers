//! Bounds and source-selection proofs.
use crate::{Error, Image, PAGE, PT_LOAD, Program, RELOCATABLE, Storage, TYPE_HASH};
#[kani::proof]
fn classify_segment() {
    let program = Program {
        index: 0,
        kind: kani::any(),
        flags: kani::any(),
        offset: 0,
        address: 0,
        virtual_address: 0,
        file_size: 0,
        size: kani::any(),
        alignment: 0,
    };
    let kind = program.flags >> 24 & 7;
    assert_eq!(
        program.loadable(),
        program.kind == PT_LOAD && program.size != 0 && kind != TYPE_HASH >> 24
    );
    assert_eq!(program.relocatable(), program.flags & RELOCATABLE != 0);
}
#[kani::proof]
#[kani::unwind(5)]
fn table_with_untrusted_count() {
    let mut image = [0u8; 84];
    image[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    image[20] = 1;
    image[40] = 52;
    image[42] = 32;
    let off: u32 = kani::any();
    let count: u16 = kani::any();
    image[28..32].copy_from_slice(&off.to_le_bytes());
    image[44..46].copy_from_slice(&count.to_le_bytes());
    let decoded = Image::parse(&image);
    assert_eq!(decoded.is_ok(), off == 52 && count == 1);
    if let Ok(source) = decoded {
        assert!(source.program(0).is_some());
        assert!(source.program(1).is_none());
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn exact_part_size() {
    let mut image = [0u8; 84];
    image[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    image[20] = 1;
    image[28] = 52;
    image[40] = 52;
    image[42] = 32;
    image[44] = 1;
    image[52] = 1;
    let size: u32 = kani::any();
    image[68..72].copy_from_slice(&size.to_le_bytes());
    image[72..76].copy_from_slice(&u32::MAX.to_le_bytes());
    let source = Image::parse(&image).unwrap();
    let bytes = [Some(b"abc".as_slice())];
    let result = Storage::Split(&bytes).payload(source, source.program(0).unwrap(), false);
    assert_eq!(result.is_ok(), size == 0 || size == 3);
    if let Err(e) = result {
        assert_eq!(e, Error::Part(0));
    }
}

#[kani::proof]
fn checked_page_rounding() {
    let end: u64 = kani::any();
    let rounded = crate::place::align(end, PAGE);
    if let Some(n) = rounded {
        assert!(n >= end && n - end < PAGE && n % PAGE == 0);
    } else {
        assert!(end > u64::MAX - (PAGE - 1));
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn short_header_rejected() {
    let bytes: [u8; 51] = kani::any();
    assert!(Image::parse(&bytes).is_err());
}
