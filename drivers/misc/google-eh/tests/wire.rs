//! Descriptor packing, size markers and two-color queue arithmetic.
use google_eh::{
    Layout, Outcome, PAGE,
    wire::{LIMIT, address, block, completed, csize, encode_block, exponent, source},
};
use hw::{BusAddr, Segment};
use proptest::prelude::*;
#[test]
fn page_descriptor() {
    let s = Segment::new(BusAddr(0x1234_5000), 4096);
    let d = Layout::Split
        .descriptor(s, BusAddr(0x12_4455_0000))
        .unwrap();
    let mut words = [0; 8];
    for (word, bytes) in words.iter_mut().zip(d.as_chunks::<8>().0) {
        *word = u64::from_le_bytes(*bytes);
    }
    assert_eq!(
        words,
        [0, 0x1234_520e, 0x12_4455_0400, 0x12_4455_0a00, 0, 0, 0, 0]
    );
    let page = Layout::Page.descriptor(s, BusAddr(0)).unwrap();
    assert_eq!(page[9], 0x51);
    assert_eq!(page[17], 8);
    assert_eq!(csize(123, Some(0x1234_5678)), Some(0x1234_5678_007b_0001));
    assert_eq!(csize(4097, None), None);
}
#[test]
fn bounds() {
    for n in [0, 1, 3, 257, 65536] {
        assert_eq!(exponent(n), None);
    }
    for b in [0, 1, 16, 4096, LIMIT + 32] {
        assert_eq!(block(b), None);
    }
    for (a, l) in [
        (0, 0),
        (1, 13),
        (64, 65),
        (0, 4097),
        (LIMIT, 1),
        (u64::MAX, 1),
    ] {
        assert_eq!(source(Segment::new(BusAddr(a), l)), None);
    }
    assert!(address(BusAddr(LIMIT - 1), 1));
    assert!(!address(BusAddr(u64::MAX), 100));
    assert_eq!(completed(4, 7, 2, 0), Some(1));
    assert_eq!(completed(4, 7, 2, 3), None);
    assert_eq!(completed(4, 7, 3, 3), None);
    assert_eq!(completed(4, 2, 2, 10), None);
    assert_eq!(completed(32768, 65535, 17, 15), Some(16));
}
#[test]
fn decoder() {
    for (layout, sel, cap, offset) in [
        (Layout::Page, 1, 4096, 0),
        (Layout::Split, 1, 2048, 0),
        (Layout::Split, 2, 1024, 2048),
        (Layout::Split, 3, 3072, 0),
    ] {
        let result = |n: u16| layout.decode(sel | u64::from(n) << 16, 2);
        assert!(result(0).is_err());
        assert_eq!(
            result(cap),
            Ok(Outcome::Compressed {
                offset,
                bytes: cap,
                hash: 0
            })
        );
        assert!(result(cap + 1).is_err());
        assert!(layout.decode(4 | (1 << 16), 2).is_err());
    }
    assert_eq!(Layout::Page.decode(1, 4), Ok(Outcome::Copied));
    assert!(Layout::Split.decode(1, 4).is_err());
}
proptest! {
    #[test]
    fn blocks(page in 0u64..(1<<28),shift in 6u32..=12,len in 1u32..=4096){
        let s=Segment::new(BusAddr(page*4096),1<<shift);
        let word=encode_block(s).unwrap();
        prop_assert_eq!(word,s.addr.0+u64::from(s.len/2));
        prop_assert_eq!(block(word),Some(s));
        let src=source(Segment::new(s.addr,len)).unwrap();
        prop_assert_eq!((src>>60)+5,u64::from(len.max(64).next_power_of_two().trailing_zeros()));
        prop_assert_eq!(src&0x00ff_ffff_ffff,s.addr.0);
    }
    #[test]
    fn outcomes(word in any::<u64>(),c in any::<u64>(),split in any::<bool>()){
        let layout=if split{Layout::Split}else{Layout::Page};
        if let Ok(result)=layout.decode(word,c){
            prop_assert!(result.bytes()<=PAGE);
            if let Outcome::Compressed{offset,bytes,..}=result{
                prop_assert_eq!(u64::from(bytes),(word>>16)&0xffff);
                prop_assert!(bytes>0);
                let max=if split{3072}else{4096};prop_assert!(offset+bytes<=max);
            }
        }
    }
    #[test]
    fn cursor(n in 1..=15u32,h in any::<u16>(),l in any::<u16>(),done in any::<u16>()){
        let depth=1<<n;
        let cycle=depth*2;
        let start=u32::from(h)%cycle;
        let size=u32::from(l)%depth;
        let distance=u32::from(done)%cycle;
        let index=|d:u32|((start+d)%cycle)as u16;
        prop_assert_eq!(completed(depth,index(0),index(size),index(distance)),(distance<=size).then_some(distance));
    }
}
