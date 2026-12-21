//! Frame and reference lifetime without a CPU mapping.
use hw::{BusAddr, NopHal, Segment, dma::HostDma};
use video::{Arena, Error, Memory, Protected, Queue, Span, Tag};

fn window() -> Arena {
    Arena::new(Segment::new(BusAddr(0x4000), 1024)).unwrap()
}

#[test]
fn retained_slot_keeps_original_owner() {
    struct Lease(u8);
    let mut allocation = Protected::new(Lease(9), window());
    assert!(allocation.mapping().is_none());
    assert!(allocation.mapping_mut().is_none());
    let mut q = Queue::<_, 1>::new(allocation, 128).unwrap();
    let tag = Tag::new(3, 77);
    let t = q.client().reserve(Span::new(128, 512), tag).unwrap();
    let bus = q.publish(&NopHal, t).unwrap();
    assert_eq!(bus, Segment::new(BusAddr(0x4080), 512));
    let (owner, state) = q.into_parts();
    let mut q = Queue::from_parts(owner, state).unwrap();
    q.complete(&NopHal, t, Span::new(32, 99), tag, true)
        .unwrap();
    q.client().release(t).unwrap();
    assert_ne!(q.state().occupied(), 0);
    q.unpin(t).unwrap();
    assert_eq!(q.state().occupied(), 0);
    assert_eq!(q.into_buffer().into_inner().0, 9);
}

#[test]
fn restore_rejects_a_change_of_domain_even_at_the_same_iova() {
    let normal = || HostDma::new([0; 1024], BusAddr(0x4000));
    let secure = || Protected::new((), window());
    let (_, state) = Queue::<_, 1>::new(normal(), 64).unwrap().into_parts();
    assert!(matches!(
        Queue::from_parts(secure(), state),
        Err(Error::Buffer)
    ));
    let (_, state) = Queue::<_, 1>::new(secure(), 64).unwrap().into_parts();
    assert!(matches!(
        Queue::from_parts(normal(), state),
        Err(Error::Buffer)
    ));
}

#[test]
fn one_session_table_keeps_both_domains_separate() {
    use video::Allocation;
    let mut mapped = Queue::<_, 1>::new(
        Allocation::<_, ()>::Mapped(HostDma::new([0u8; 1024], BusAddr(0x1000))),
        64,
    )
    .unwrap();
    let mut protected =
        Queue::<_, 1>::new(Allocation::Protected(Protected::new((), window())), 64).unwrap();
    for (secure, q) in [(false, &mut mapped), (true, &mut protected)] {
        let tag = Tag::default();
        let t = q.client().reserve(Span::prefix(64), tag).unwrap();
        let expected = if secure {
            Err(Error::Ownership)
        } else {
            Ok(())
        };
        assert_eq!(q.client().write(&NopHal, t, 3, &[44]), expected);
        q.publish(&NopHal, t).unwrap();
        q.complete(&NopHal, t, Span::prefix(64), tag, false)
            .unwrap();
        let mut dst = [7];
        assert_eq!(q.client().read(&NopHal, t, 3, &mut dst), expected);
        assert_eq!(dst, [if secure { 7 } else { 44 }]);
        q.client().release(t).unwrap();
    }
}
