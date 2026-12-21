//! Best-fit policy, address reuse and disjoint access.
mod common;
use common::{PAGE, complete, running};
use hw::{DmaBuffer, NopHal};
use proptest::prelude::*;
use qtee_shmbridge::{Error, Invalid, Lease, Slot};
#[test]
fn smallest_hole_then_earliest_tie() {
    let mut slots = [Slot::EMPTY; 10];
    let (mut c, mut f) = running(&mut slots, &mut [], 12);
    let [head, left, middle, right, tail] =
        [4, 1, 2, 1, 2].map(|n| c.allocate(&NopHal, PAGE * n).unwrap());
    for t in [head, middle, tail] {
        c.free(&NopHal, t).unwrap();
    }
    // Holes of 4, 2 and 4 pages. A two-page request must occupy
    // the middle gap, then a one-page request takes the first gap.
    let short = c.allocate(&NopHal, PAGE + 1).unwrap();
    assert_eq!(short.offset(), middle.offset());
    let first = c.allocate(&NopHal, 1).unwrap();
    assert_eq!(first.offset(), 0);
    assert_eq!(
        c.allocate(&NopHal, PAGE * 5),
        Err(Error::Invalid(Invalid::Space))
    );
    assert_eq!(c.free(&NopHal, middle), Err(Error::Invalid(Invalid::Stale)));
    for t in [first, right, left, short] {
        c.free(&NopHal, t).unwrap();
    }
    let full = c.allocate(&NopHal, PAGE * 12).unwrap();
    assert_eq!(full.region(), c.region());
    c.free(&NopHal, full).unwrap();
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
#[test]
fn contiguous_view_isolation_and_scrubbing() {
    let mut slots = [Slot::EMPTY; 2];
    let (mut c, mut f) = running(&mut slots, &mut [], 3);
    let a = c.allocate(&NopHal, 7).unwrap();
    let b = c.allocate(&NopHal, 9).unwrap();
    assert_eq!(c.allocate(&NopHal, 1), Err(Error::Invalid(Invalid::Space)));
    c.view(a).unwrap().write_u64_le(PAGE - 8, u64::MAX);
    c.view(b).unwrap().write_u64_le(0, 42);
    c.free(&NopHal, a).unwrap();
    let recycled = c.allocate(&NopHal, 7).unwrap();
    assert_eq!(a.bus_addr(), recycled.bus_addr());
    assert_ne!(a, recycled);
    assert!(c.flush(&NopHal, a).is_err());
    assert!(c.invalidate(&NopHal, a).is_err());
    assert_eq!(c.view(recycled).unwrap().read_u64_le(PAGE - 8), 0);
    assert_eq!(c.view(b).unwrap().read_u64_le(0), 42);
    c.free(&NopHal, b).unwrap();
    c.free(&NopHal, recycled).unwrap();
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
#[test]
fn impossible_sizes_have_no_side_effect() {
    let mut slots = [Slot::EMPTY];
    let (mut c, mut f) = running(&mut slots, &mut [], 1);
    for n in [0, usize::MAX, usize::MAX - 1024] {
        assert_eq!(c.allocate(&NopHal, n), Err(Error::Invalid(Invalid::Size)));
    }
    assert_eq!(
        c.allocate(&NopHal, PAGE + 1),
        Err(Error::Invalid(Invalid::Space))
    );
    assert_eq!(c.allocations(), 0);
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
fn best(used: &[bool], n: usize) -> Option<usize> {
    let mut holes = Vec::new();
    let mut cursor = 0;
    for (i, _) in used
        .iter()
        .enumerate()
        .filter(|(_, v)| **v)
        .chain(core::iter::once((used.len(), &true)))
    {
        if i - cursor >= n {
            holes.push((i - cursor, cursor));
        }
        cursor = i + 1;
    }
    holes.into_iter().min().map(|(_, start)| start)
}
proptest! {
 #[test]
 fn occupancy_matches_bitmap(ops in proptest::collection::vec(0u8..=9,1..40)){
    let mut slots=[Slot::EMPTY;12];
    let (mut c,mut f)=running(&mut slots,&mut [],12);
    let mut live:Vec<Lease>=Vec::new();
    let mut used=[false;12];
    for op in ops{
        if op>=6 && !live.is_empty(){
            let t=live.swap_remove(usize::from(op)%live.len());
            used[t.offset()/PAGE..(t.offset()+t.size())/PAGE].fill(false);
            c.free(&NopHal,t).unwrap();
        }else{
            let pages=usize::from(op%5)+1;
            let ticket=c.allocate(&NopHal,pages*PAGE-5);
            prop_assert_eq!(ticket.ok().map(|t|t.offset()/PAGE),best(&used,pages));
            if let Ok(t)=ticket {
                prop_assert_eq!(t.size(),pages*PAGE);
                let start=t.offset()/PAGE;
                used[start..start+pages].fill(true);
                live.push(t);
            }
        }
        prop_assert_eq!(c.allocations(),live.len());
    }
    for t in live{c.free(&NopHal,t).unwrap();}
    complete(c.stop(&mut f,&NopHal)).unwrap();
 }
}
