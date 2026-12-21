//! Symbolic frame geometry, slot reuse and bounded DMA arithmetic.
use crate::{Arena, Crop, Error, Ownership, Queue, Size, Span, Tag};
use hw::{BusAddr, NopHal, Segment, dma::HostDma};

#[kani::proof]
fn span_bounds() {
    let s = Span::new(kani::any(), kani::any());
    let n: u32 = kani::any();
    assert_eq!(
        s.fits(n),
        u64::from(s.offset) + u64::from(s.len) <= u64::from(n)
    );
    let other = Span::new(kani::any(), kani::any());
    assert_eq!(s.overlaps(other), other.overlaps(s));
    assert_eq!(s.overlaps(s), s.len != 0);
}

#[kani::proof]
fn absolute_windows() {
    let s = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok(a) = Arena::new(s) {
        assert!(s.end() <= 1u64 << 32 && s.len > 0);
        let span = Span::new(kani::any(), kani::any());
        if let Ok(p) = a.resolve(span) {
            assert!(p.addr.0 >= s.addr.0 && p.end() <= s.end());
            assert_eq!(a.offset(p.addr.0 as u32), Some(span.offset));
        }
    }
}

#[kani::proof]
fn aligned_cursor() {
    let base: u32 = kani::any();
    let Ok(a) = Arena::new(Segment::new(BusAddr(u64::from(base)), kani::any())) else {
        return;
    };
    let mut c = a.cursor();
    let n: u32 = kani::any();
    if let Ok(s) = c.take(n, 256) {
        assert_eq!(s.addr.0 & 255, 0);
        assert!(s.addr.0 >= u64::from(base) && s.end() <= a.segment().end());
        assert!(c.used() >= n && c.used() - n < 256);
    } else {
        assert_eq!(c.used(), 0);
    }
    assert_eq!(c.used() + c.remaining(), a.bytes());
}

#[kani::proof]
fn display_bounds() {
    let coded = Size {
        width: kani::any(),
        height: kani::any(),
    };
    let left: u16 = kani::any();
    let top: u16 = kani::any();
    let right: u16 = kani::any();
    let bottom: u16 = kani::any();
    if let Ok(crop) = coded.crop(left, top, right, bottom) {
        assert!(crop.fits(coded));
        assert_eq!(left + crop.size.width + right, coded.width);
        assert_eq!(top + crop.size.height + bottom, coded.height);
    }
    assert_eq!(Crop::full(coded).fits(coded), coded.pixels() != 0);
}

#[kani::proof]
#[kani::unwind(4)]
fn either_reference_release_order() {
    let h = NopHal::new();
    let mut q = Queue::<_, 1>::new(HostDma::new([0u8; 16], BusAddr(32)), 4).unwrap();
    let t = q
        .client()
        .reserve(Span::prefix(16), Tag::default())
        .unwrap();
    q.publish(&h, t).unwrap();
    q.complete(&h, t, Span::prefix(8), Tag::default(), true)
        .unwrap();
    if kani::any() {
        q.client().release(t).unwrap();
        assert_eq!(q.state().frame(t).unwrap().ownership, Ownership::Reference);
        assert_eq!(
            q.client().reserve(Span::prefix(16), Tag::default()),
            Err(Error::Overlap)
        );
        q.unpin(t).unwrap();
    } else {
        q.unpin(t).unwrap();
        assert_eq!(
            q.state().frame(t).unwrap().ownership,
            Ownership::Ready { retained: false }
        );
        q.client().release(t).unwrap();
    }
    let n = q
        .client()
        .reserve(Span::prefix(16), Tag::default())
        .unwrap();
    assert_eq!(t.index(), n.index());
    assert_ne!(t.generation(), n.generation());
    assert_eq!(q.staged(t), Err(Error::Stale));
}

#[kani::proof]
#[kani::unwind(4)]
fn invalid_payload_retains_device() {
    let h = NopHal::new();
    let mut q = Queue::<_, 1>::new(HostDma::new([0u8; 16], BusAddr(32)), 4).unwrap();
    let t = q
        .client()
        .reserve(Span::prefix(16), Tag::default())
        .unwrap();
    q.publish(&h, t).unwrap();
    let p = Span::new(kani::any(), kani::any());
    let result = q.complete(&h, t, p, Tag::default(), kani::any());
    assert_eq!(result.is_ok(), p.fits(16));
    if result.is_err() {
        assert_eq!(q.state().frame(t).unwrap().ownership, Ownership::Device);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn protected_lease_preserves_only_valid_windows() {
    use crate::{Memory, Protected};
    let s = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok(window) = Arena::new(s) {
        let token: u32 = kani::any();
        let mut lease = Protected::new(token, window);
        assert_eq!(Arena::of(&lease), Ok(window));
        assert!(lease.mapping().is_none());
        assert!(lease.mapping_mut().is_none());
        assert_eq!(lease.into_inner(), token);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn mixed_queue_checks_the_actual_domain() {
    use crate::{Allocation, Memory, Protected};
    let base = BusAddr(4096);
    let protected: bool = kani::any();
    let ordinary = HostDma::new([0u8; 4], base);
    let window = Arena::of(&ordinary).unwrap();
    let mut allocation = if protected {
        Allocation::Protected(Protected::new((), window))
    } else {
        Allocation::Mapped(ordinary)
    };
    assert_eq!(allocation.is_protected(), protected);
    assert_eq!(allocation.mapping_mut().is_none(), protected);
    assert_eq!(allocation.iova(), base);
    assert_eq!(allocation.bytes(), 4);
}
