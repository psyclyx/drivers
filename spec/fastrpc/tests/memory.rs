//! Shared metadata extents, disjoint records and range checks.
use fastrpc::{Argument, Error, Layout, Page, Protocol, Scalars, Space};
use proptest::prelude::*;
fn layout() -> Layout {
    Layout::new(
        Protocol::Downstream,
        Scalars::new(0, 3, 1, 1, 1, 0).unwrap(),
    )
}
#[test]
fn sizes_and_pages() {
    let l = layout();
    assert_eq!(l.releases(), 120);
    assert_eq!(l.crcs(), 248);
    assert_eq!(l.poll(), 504);
    assert_eq!(l.counters(), Some(508));
    assert_eq!(l.metadata(), 604);
    assert_eq!(l.inline(), 640);
    let main = Layout::new(Protocol::Mainline, l.scalars());
    assert_eq!(main.counters(), None);
    assert_eq!(main.metadata(), 508);
    assert_eq!(main.inline(), 512);
    let p = Page::new(4096, 12_288).unwrap();
    assert_eq!(l.advertised(p, 5000).unwrap().size(), 4096);
    assert_eq!(main.advertised(p, 5000).unwrap().size(), 8192);
    assert!(l.advertised(p, 12_289).is_err());
    assert!(l.advertised(p, 603).is_err());
    assert!(p.span(0, 0).is_err());
    assert_eq!(p.span(4095, 2), Page::new(4096, 8192));
    assert!(!p.overlaps(Page::new(p.end(), 4096).unwrap()));
}
#[test]
fn argument_triplets() {
    let l = layout();
    let mut data = [0; 604];
    let page = Space::Bank(3).region(8192, 8192).unwrap();
    let (arg, span) = Argument::buffer(page, 0x7000, 4095, 20).unwrap();
    let args = [
        (arg, Some(span)),
        (Argument::EMPTY, None),
        (
            Argument::Handle {
                fd: 5,
                offset: 4,
                bytes: 128,
            },
            Some(page),
        ),
    ];
    for (i, (a, p)) in args.into_iter().enumerate() {
        let record = l.descriptor(i, a, p).unwrap();
        let at = record.offsets(l).unwrap();
        data[at.argument..at.argument + 16].copy_from_slice(&record.argument().bytes());
        data[at.list..at.list + 8].copy_from_slice(&record.list());
        data[at.page..at.page + 16].copy_from_slice(&record.page_bytes());
        assert_eq!(l.read(&data, i), Ok(record));
    }
    assert_eq!(
        &data[32..48],
        &[5, 0, 0, 0, 4, 0, 0, 0, 128, 0, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        &data[48..72],
        &[
            1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0
        ]
    );
    for (i, pos) in [(0, 52), (0, 48), (2, 44), (1, 88), (1, 16)] {
        let mut wrong = data;
        wrong[pos] = 0xff;
        assert!(l.read(&wrong, i).is_err());
    }
    assert_eq!(l.read(&data[..603], 0), Err(Error::Length));
    assert_eq!(l.read(&data, 3), Err(Error::Argument));
}
#[test]
fn disallow_alias_growth() {
    let m = Page::new(4096, 8192).unwrap();
    let l = layout();
    let (a, p) = Argument::buffer(m, 0x4000, 0, 1).unwrap();
    assert!(l.descriptor(0, a, Some(m)).is_err());
    assert!(l.descriptor(0, a, Some(p)).is_ok());
    assert!(l.descriptor(2, a, Some(p)).is_err());
    assert!(
        l.descriptor(
            2,
            Argument::Handle {
                fd: 6,
                offset: 8100,
                bytes: 100
            },
            Some(m)
        )
        .is_err()
    );
    assert!(Argument::buffer(m, u64::MAX - 4095, 4095, 2).is_err());
    assert!(Argument::buffer(m, 16, 1, 2).is_err());
    assert!(Argument::buffer(m, 4096, 8191, 2).is_err());
    assert!(Page::new(u64::MAX - 4095, 4096).is_err());
}
#[test]
fn bank_boundaries() {
    let last = Space::Bank(15).region(0xffff_f000, 4096).unwrap();
    assert_eq!(last.address(), 0x000f_ffff_f000);
    assert!(Space::Bank(0).untag(last).is_err());
    assert!(Space::Bank(15).region(0xffff_f000, 8192).is_err());
    assert!(Space::Bank(16).region(0, 4096).is_err());
    assert_eq!(Space::Bank(15).untag(last), Ok(0xffff_f000));
    assert_eq!(Page::parse(&last.bytes()), Ok(last));
}
proptest! {
 #[test]
 fn minimal_page_span(start in 0..16384u64,length in 0..=16384u64){
 let m=Page::new(0x8000,16384).unwrap();
 let truncated=m.span(start,length);
 if length==0||start+length>m.size(){prop_assert!(truncated.is_err());}
 else{
 let sub=truncated.unwrap();
 prop_assert_eq!(sub.address(),m.address()+start/4096*4096);
 prop_assert_eq!(sub.end(),m.address()+(start+length).div_ceil(4096)*4096);
 }
 }
}
#[test]
fn wide_bank_holds_large_addresses() {
    let space = Space::Wide(13);
    let page = space.region(0x3_ffff_f000, 4096).unwrap();
    assert_eq!(page.address(), 0x0d00_0003_ffff_f000);
    assert_eq!(space.untag(page), Ok(0x3_ffff_f000));
    assert_eq!(Space::Wide(12).untag(page), Err(Error::Address));
    assert_eq!(space.region((1 << 56) - 4096, 8192), Err(Error::Address));
    assert_eq!(space.region(1 << 56, 4096), Err(Error::Address));
}
