//! Reference schedules, alias rejection and bounds around DMA buffers.
use blit::{
    Access::{Read, Write},
    Address, Error, Image, Layout, Pool, Rect, Storage, Ticket,
};
use hw::{BusAddr, NopHal, Segment, dma::HostDma};
use proptest::prelude::*;

type Buf = HostDma<Vec<u8>>;
type Queue = Pool<Buf, 4, 4>;
fn map(base: u64, n: usize) -> Buf {
    Buf::new(vec![0; n], BusAddr(base))
}
fn pool() -> Queue {
    Queue::new(
        [0x1000, 0x2000, 0x3000, 0x4000].map(|b| map(b, 4096)),
        0xffff,
    )
    .unwrap()
}
fn nv12() -> Layout {
    Layout::sequential([64, 64, 0, 0], [2048, 1024, 0, 0], [64, 64, 0, 0]).unwrap()
}
#[test]
fn complete_mappings_are_checked() {
    type Pair = Pool<Buf, 2, 1>;
    assert_eq!(
        Pair::new([map(0x1000, 64), map(0x103f, 64)], 0xffff).err(),
        Some(Error::Overlap)
    );
    assert!(Pair::new([map(0x1000, 64), map(0x1040, 64)], 0x107f).is_ok());
    assert_eq!(
        Pair::new([map(0x1000, 64), map(0x1040, 64)], 0x107e).err(),
        Some(Error::Mapping)
    );
    assert!(Pair::new([map(0, 64), map(0xffff_ffc0, 64)], 0xffff_ffff).is_ok());
    assert_eq!(
        Pair::new([map(0, 64), map(u64::MAX - 62, 64)], u64::MAX).err(),
        Some(Error::Mapping)
    );
    assert_eq!(
        Pair::new([map(0, 0), map(1, 4)], u64::MAX).err(),
        Some(Error::Mapping)
    );
    assert_eq!(Pool::<Buf, 0, 1>::new([], 0).err(), Some(Error::Capacity));
    assert_eq!(
        Pool::<Buf, 1, 65>::new([map(0, 1)], 0).err(),
        Some(Error::Capacity)
    );
    let p = pool();
    assert_eq!(
        p.check_disjoint(Segment::new(BusAddr(0x0fff), 2)),
        Err(Error::Overlap)
    );
    assert_eq!(p.check_disjoint(Segment::new(BusAddr(0x5000), 16)), Ok(()));
    assert_eq!(
        p.check_disjoint(Segment::new(BusAddr(u64::MAX), 1)),
        Err(Error::Mapping)
    );
}
#[test]
fn staging_and_drop_leave_no_dma_ownership() {
    let h = NopHal::new();
    let mut q = pool();
    assert_eq!(q.plan(4).err(), Some(Error::Index));
    {
        let mut draft = q.plan(0).unwrap();
        assert_eq!(draft.slot(), 0);
        assert_eq!(draft.bind(Address::base(4), 64, 1, Read), Err(Error::Index));
        assert_eq!(
            draft.bind(Address::new(1, 1), 64, 16, Read),
            Err(Error::Mapping)
        );
        assert_eq!(
            draft.bind(Address::new(1, 4095), 2, 1, Read),
            Err(Error::Mapping)
        );
        draft.bind(Address::new(1, 128), 128, 16, Write).unwrap();
        assert_eq!(
            draft.bind(Address::base(1), 8, 1, Read),
            Err(Error::Overlap)
        );
        assert_eq!(
            draft.bind(Address::base(1), 8, 1, Write),
            Err(Error::Overlap)
        );
    }
    assert_eq!(q.client().busy(), 0);
    assert_eq!(q.pending(), 0);
    let t = q.plan(0).unwrap().publish(&h);
    assert_eq!(t.generation(), 1);
    assert_eq!(q.plan(0).err(), Some(Error::Busy));
    assert_eq!(q.ticket(0), Some(t));
    q.complete(&h, t).unwrap();
    assert_eq!(q.complete(&h, t), Err(Error::Stale));
}
#[test]
fn concurrent_reads_block_reuse_until_the_last_job() {
    let mut q = pool();
    let h = NopHal::new();
    let src = Address::new(0, 64);
    q.client().write(src, b"sample").unwrap();
    let mut submit = |slot, dst| {
        let mut job = q.plan(slot).unwrap();
        job.bind(src, 1024, 64, Read).unwrap();
        job.bind(src, 8, 8, Read).unwrap();
        job.bind(Address::base(dst), 64, 32, Write).unwrap();
        job.publish(&h)
    };
    let a = submit(3, 1);
    let b = submit(2, 2);
    assert_eq!(q.pending(), a.bit() | b.bit());
    assert_eq!(q.client().busy(), 7);
    assert_eq!(q.client().clear(src, 8), Err(Error::Busy));
    assert_eq!(q.plan(0).unwrap().bind(src, 8, 8, Write), Err(Error::Busy));
    assert_eq!(
        q.plan(1).unwrap().bind(Address::base(2), 8, 8, Read),
        Err(Error::Busy)
    );
    q.complete(&h, b).unwrap();
    assert_eq!(q.client().busy(), 3);
    assert_eq!(q.client().read(src, &mut [0; 4]), Err(Error::Busy));
    q.client().write(Address::base(2), b"idle").unwrap();
    q.complete(&h, a).unwrap();
    assert_eq!(q.client().busy(), 0);
    let mut dst = [0; 6];
    q.client().read(src, &mut dst).unwrap();
    assert_eq!(&dst, b"sample");
}
#[test]
fn reset_preserves_sequence_and_rejects_old_cookies() {
    let mut q = pool();
    let h = NopHal::new();
    let first = q.plan(2).unwrap().publish(&h);
    q.reset(&h);
    let second = q.plan(2).unwrap().publish(&h);
    assert_eq!(first.index(), second.index());
    assert_eq!(first.generation() + 1, second.generation());
    assert_eq!(q.complete(&h, first), Err(Error::Stale));
    assert!(q.active(second));
    q.complete(&h, second).unwrap();
    assert_eq!(q.into_buffers().len(), 4);
}
#[test]
fn packed_and_split_planes() {
    let h = NopHal::new();
    let mut q = pool();
    let mut job = q.plan(3).unwrap();
    let planes = job.image(Storage::one(0), nv12(), Read).unwrap();
    assert_eq!(planes.segments[0], Segment::new(BusAddr(0x1000), 2048));
    assert_eq!(planes.segments[1], Segment::new(BusAddr(0x1800), 1024));
    let mut parts = [Address::base(1); 4];
    assert_eq!(
        job.image(Storage::Split(parts), nv12(), Write),
        Err(Error::Overlap)
    );
    parts[1] = Address::new(1, 2048);
    let same = job.image(Storage::Split(parts), nv12(), Write).unwrap();
    assert_eq!(same.segments[1].addr, BusAddr(0x2800));
    parts[0] = Address::base(2);
    parts[1] = Address::new(3, 32);
    assert_eq!(
        job.image(Storage::Split(parts), nv12(), Read),
        Err(Error::Mapping)
    );
    parts[1] = Address::new(3, 64);
    let split = job.image(Storage::Split(parts), nv12(), Read).unwrap();
    assert_eq!(split.segments[1].addr, BusAddr(0x4040));
    let t = job.publish(&h);
    assert_eq!(q.client().busy(), 15);
    q.complete(&h, t).unwrap();
}
#[test]
fn metadata_before_pixel_data() {
    let layout = Layout {
        pitch: [128, 128, 64, 64],
        bytes: [1024, 512, 256, 128],
        offsets: [256, 1408, 0, 1280],
        align: [128; 4],
        total: 2048,
    };
    let base = Segment::new(BusAddr(0x1_0000), 2048);
    let result = layout.packed(base).unwrap();
    assert_eq!(
        result.segments.map(|s| s.addr.0),
        [0x1_0100, 0x1_0580, 0x1_0000, 0x1_0500]
    );
    assert_eq!(
        layout.packed(Segment::new(base.addr, 2047)),
        Err(Error::Mapping)
    );
    assert_eq!(
        layout.packed(Segment::new(BusAddr(0x1_0001), 2048)),
        Err(Error::Mapping)
    );
    assert_eq!(
        Layout {
            offsets: [256, 1407, 0, 1280],
            ..layout
        }
        .check(),
        Err(Error::Overlap)
    );
    assert_eq!(
        Layout {
            total: 1900,
            ..layout
        }
        .check(),
        Err(Error::Layout)
    );
    assert_eq!(
        Layout {
            align: [7; 4],
            ..layout
        }
        .check(),
        Err(Error::Layout)
    );
    assert_eq!(
        Layout::sequential([0; 4], [0; 4], [1; 4]),
        Err(Error::Layout)
    );
    assert_eq!(
        Layout::sequential([0; 4], [u32::MAX, 1, 0, 0], [4; 4]),
        Err(Error::Layout)
    );
}
#[test]
fn idle_bounds() {
    let mut q = pool();
    let mut c = q.client();
    assert_eq!(c.region(3), Ok(Segment::new(BusAddr(0x4000), 4096)));
    assert_eq!(c.region(4), Err(Error::Index));
    assert_eq!(c.clear(Address::new(0, 4094), 2), Ok(()));
    assert_eq!(c.write(Address::new(1, 4096), &[1]), Err(Error::Mapping));
    assert_eq!(
        c.read(Address::new(1, u32::MAX), &mut []),
        Err(Error::Mapping)
    );
    assert_eq!(c.read(Address::new(1, 4096), &mut []), Ok(()));
}
#[test]
fn crops_must_match_the_sampling_grid() {
    let mut image = Image::new((), 16, 8, Storage::one(0));
    assert!(image.check(16, (2, 2)).is_ok());
    assert_eq!(image.check(15, (1, 1)), Err(Error::Geometry));
    for crop in [
        Rect::new(-2, 0, 4, 4),
        Rect::new(0, 0, 0, 4),
        Rect::new(4, 0, 14, 6),
        Rect::new(2, 3, 6, 2),
        Rect::new(2, 2, 5, 4),
    ] {
        image.crop = crop;
        assert_eq!(image.check(16, (2, 2)), Err(Error::Geometry));
    }
    image.crop = Rect::new(2, 3, 4, 5);
    assert_eq!(image.check(16, (2, 1)), Ok(()));
    assert_eq!(image.check(16, (0, 1)), Err(Error::Geometry));
}
proptest! {
    #[test]
    fn schedule_matches_an_independent_slot_table(ops in proptest::collection::vec((0usize..4,0u8..4,0u8..4,0u8..10),1..80)){
        let mut jobs:[Option<(Ticket,u8,u8)>;4]=[None;4];
        let h=NopHal::new();
        let mut q=pool();
        for (slot,src,dst,op) in ops{
            if op==0{q.reset(&h);jobs.fill(None);}
            else if let Some((t,_,_))=jobs[slot].take(){q.complete(&h,t).unwrap();}
            else{
                let available=src!=dst&&!jobs.iter().flatten().any(|(_,s,d)|src==*d||dst==*s||dst==*d);
                let mut job=q.plan(slot).unwrap();
                let ok=job.image(Storage::one(src),nv12(),Read).is_ok()
                    &&job.image(Storage::one(dst),nv12(),Write).is_ok();
                prop_assert_eq!(ok,available);
                if ok{jobs[slot]=Some((job.publish(&h),src,dst));}
            }
            let busy=jobs.iter().flatten().fold(0,|v,(_,s,d)|v|1u64<<*s|1u64<<*d);
            let slots=jobs.iter().flatten().fold(0,|v,(t,_,_)|v|t.bit());
            prop_assert_eq!(q.pending(),slots);
            prop_assert_eq!(q.client().busy(),busy);
        }
    }
    #[test]
    fn layouts_fit_every_lane(bytes in any::<[u32;4]>(),shift in 0u32..16){
        let align=1u32<<shift;
        let mut end=0u64;
        for n in bytes{
            if n!=0{end=end.next_multiple_of(u64::from(align))+u64::from(n);}
        }
        let layout=Layout::sequential([0;4],bytes,[align;4]);
        prop_assert_eq!(layout.is_ok(),end!=0&&u32::try_from(end).is_ok());
        if let Ok(layout)=layout{
            let image=layout.packed(Segment::new(BusAddr(0),layout.total)).unwrap();
            for (s,n) in image.segments.into_iter().zip(bytes){
                prop_assert_eq!(s.len,n);
                prop_assert_eq!(s.addr.0%u64::from(align),0);
                prop_assert!(s.end()<=end);
            }
        }
    }
}

#[test]
fn live_endpoints_need_no_dummy_mapping() {
    let h = NopHal::new();
    assert_eq!(
        Pool::<Buf, 0, 0>::for_stream([], 0).err(),
        Some(Error::Capacity)
    );
    let mut p = Pool::<Buf, 0, 2>::for_stream([], 0).unwrap();
    let mut plan = p.plan(0).unwrap();
    assert_eq!(
        plan.image(Storage::one(0), nv12(), Write),
        Err(Error::Index)
    );
    let first = plan.publish(&h);
    assert_eq!(p.plan(0).err(), Some(Error::Busy));
    let second = p.plan(1).unwrap().publish(&h);
    assert_eq!(p.pending(), 3);
    assert_eq!(p.client().busy(), 0);
    assert_eq!(
        p.client().read(Address::base(0), &mut [0]),
        Err(Error::Index)
    );
    p.complete(&h, second).unwrap();
    assert_eq!(p.pending(), 1);
    p.reset(&h);
    assert_eq!(p.complete(&h, first), Err(Error::Stale));
    assert_ne!(p.plan(0).unwrap().publish(&h), first);
}

#[test]
fn only_the_current_reader_can_lend_to_a_synchronized_peer() {
    use hw::DmaBuffer;
    let h = NopHal::new();
    let mut p =
        Pool::<_, 3, 1>::new([0x1000, 0x2000, 0x3000].map(|at| map(at, 512)), 0xffff).unwrap();
    let at = Address::new(0, 32);
    let mut plan = p.plan(0).unwrap();
    plan.bind(at, 480, 16, Read).unwrap();
    plan.bind(Address::base(1), 512, 16, Write).unwrap();
    let ticket = plan.publish(&h);
    assert_eq!(p.input_view(ticket, at, 481).err(), Some(Error::Mapping));
    assert_eq!(p.input_view(ticket, at, 0).err(), Some(Error::Mapping));
    for i in [1, 2] {
        assert_eq!(
            p.input_view(ticket, Address::base(i), 16).err(),
            Some(Error::Busy)
        );
    }
    assert_eq!(
        p.input_view(ticket, Address::base(255), 16).err(),
        Some(Error::Index)
    );
    let view = p.input_view(ticket, at, 480).unwrap();
    assert_eq!(view.bus_addr(), BusAddr(0x1020));
    assert_eq!(view.len(), 480);
    assert_eq!(p.client().read(at, &mut [0]), Err(Error::Busy));
    p.complete(&h, ticket).unwrap();
    let mut next = p.plan(0).unwrap();
    next.bind(at, 480, 16, Read).unwrap();
    next.publish(&h);
    assert_eq!(p.input_view(ticket, at, 480).err(), Some(Error::Stale));
}

#[test]
fn protected_planes_require_an_explicit_layer_and_agree_on_ownership() {
    use hw::dma::memory::{Allocation, Protected};
    let secure =
        |addr| Allocation::Protected(Protected::new(addr, Segment::new(BusAddr(addr), 4096)));
    let mut pool = Pool::<_, 3, 2>::new(
        [
            Allocation::Mapped(map(0x1000, 4096)),
            secure(0x2000),
            secure(0x4000),
        ],
        0xffff,
    )
    .unwrap();
    let split = |a, b| Storage::Split([a, b, 0xff, 0xff].map(Address::base));
    let mut p = pool.plan(0).unwrap();
    for storage in [split(0, 1), split(1, 0)] {
        assert_eq!(p.layer(storage, nv12(), Write), Err(Error::Protection));
    }
    assert_eq!(
        p.image(Storage::one(1), nv12(), Read),
        Err(Error::Protection)
    );
    assert_eq!(
        p.bind(Address::base(1), 64, 1, Write),
        Err(Error::Protection)
    );
    assert!(!p.layer(Storage::one(0), nv12(), Read).unwrap().1);
    assert!(p.layer(split(1, 2), nv12(), Write).unwrap().1);
    let ticket = p.publish(&NopHal);
    assert_eq!(pool.client().busy(), 0b111);
    assert_eq!(
        pool.plan(1).unwrap().layer(Storage::one(1), nv12(), Read),
        Err(Error::Busy)
    );
    pool.complete(&NopHal, ticket).unwrap();
    let [_, Allocation::Protected(a), Allocation::Protected(b)] = pool.into_buffers() else {
        panic!()
    };
    assert_eq!((a.into_inner(), b.into_inner()), (0x2000, 0x4000));
}

#[test]
fn protected_allocations_exclude_cpu_access_even_while_idle() {
    use hw::dma::memory::{Allocation, Protected};
    let owner = Protected::new((), Segment::new(BusAddr(64), 64));
    let mut pool = Pool::<_, 2, 1>::new(
        [
            Allocation::Protected(owner),
            Allocation::Mapped(map(128, 32)),
        ],
        255,
    )
    .unwrap();
    let mut client = pool.client();
    let at = Address::base(0);
    assert_eq!(client.is_protected(0), Ok(true));
    assert_eq!(client.is_protected(1), Ok(false));
    assert_eq!(client.is_protected(2), Err(Error::Index));
    assert_eq!(client.clear(at, 16), Err(Error::Protection));
    assert_eq!(client.write(at, &[3]), Err(Error::Protection));
    let mut byte = [72];
    assert_eq!(client.read(at, &mut byte), Err(Error::Protection));
    assert_eq!(byte, [72]);
    client.write(Address::base(1), &[4]).unwrap();
    client.read(Address::base(1), &mut byte).unwrap();
    assert_eq!(byte, [4]);
}
