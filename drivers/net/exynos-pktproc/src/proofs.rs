//! Queue and slot arithmetic.
use crate::wire::{advance, distance};
#[kani::proof]
fn ring() {
    let n: u32 = kani::any();
    let from: u32 = kani::any();
    let step: u32 = kani::any();
    kani::assume(n > 1 && from < n && step < n);
    let to = advance(from, step, n);
    assert!(to < n);
    assert_eq!(distance(from, to, n), step);
}

#[kani::proof]
fn uplink_ownership() {
    use crate::tx::TxState;
    // All queue positions fit in the advertised descriptor count.
    let n = u32::from(kani::any::<u16>());
    let index = || u32::from(kani::any::<u16>());
    let (rear, published, done, new) = (index(), index(), index(), index());
    kani::assume(n > 1 && rear < n && published < n && done < n && new < n);
    kani::assume(distance(rear, published, n) <= distance(rear, done, n));
    let mut state = TxState {
        rear,
        published,
        done,
    };
    if let Ok(space) = state.observe(new, n) {
        assert!(distance(rear, new, n) <= distance(rear, published, n));
        assert_eq!(space.free + space.pending + space.staged, n - 1);
        assert_eq!(state.rear, new);
    } else {
        assert_eq!(state.rear, rear);
    }
}
#[kani::proof]
fn socket_ownership() {
    use crate::rx::RxState;
    use cpif::pktproc::RxFormat;
    let n = u32::from(kani::any::<u16>());
    let index = || u32::from(kani::any::<u16>());
    let (done, observed, posted, new) = (index(), index(), index(), index());
    kani::assume(n > 1 && done < n && observed < n && posted < n && new < n);
    kani::assume(distance(done, observed, n) <= distance(done, posted, n));
    let mut state = RxState {
        done,
        observed,
        posted,
        sequence: 0,
    };
    if let Ok(available) = state.observe(new, n, RxFormat::Socket) {
        assert!(available >= distance(done, observed, n));
        assert!(available <= distance(done, posted, n));
        assert_eq!(state.observed, new);
    } else {
        assert_eq!(state.observed, observed);
    }
}
#[kani::proof]
fn paged_stride() {
    use crate::{Downlink, Region, Regions};
    let n: u16 = kani::any();
    let front: u16 = kani::any();
    let tail: u16 = kani::any();
    let regions = Regions {
        info: Region::new(0, 128),
        descriptors: Region::new(128, 3968),
        buffers: Region::new(4096, kani::any()),
    };
    let rx = Downlink::sockets(regions, 4, n);
    if let Ok(d) = rx.for_pages(4096, front, tail, 32768) {
        assert!(d.slot.is_power_of_two());
        assert!(d.slot >= u32::from(n) + u32::from(front) + u32::from(tail));
        assert!(d.reserve > 0);
        assert!(d.regions.buffers.len <= regions.buffers.len);
        assert!(d.regions.buffers.len.is_multiple_of(4 * 4096));
    }
}

#[kani::proof]
#[kani::unwind(24)]
fn valid_regions() {
    use crate::{Config, Downlink, Region, Regions};
    use cpif::{Protocol, pktproc::Address};
    let slots = u32::from(kani::any::<u16>());
    let descriptors = u32::from(kani::any::<u16>());
    let regions = Regions {
        info: Region::new(0, 64),
        descriptors: Region::new(64, descriptors),
        buffers: Region::new(1024, slots),
    };
    let cfg = Config {
        base: 0,
        address: Address::Bits36,
        protocol: Protocol::Sit,
        extended: true,
        rx: Some(Downlink::sockets(regions, 1, 256)),
        tx: None,
    };
    if let Ok(layout) = cfg.layout() {
        let q = layout.rx(0).unwrap();
        assert!(q.count >= 2);
        assert!(q.descriptors + q.stride * q.count <= q.buffers);
        assert!(q.buffers + q.slot * q.count <= layout.bytes());
    }
}

#[kani::proof]
fn contiguous_aggregate() {
    use crate::port::Position;
    let position = || Position {
        generation: kani::any(),
        queue: kani::any(),
        sequence: kani::any(),
    };
    let (a, b) = (position(), position());
    if b.follows(a) {
        assert_eq!(a.generation, b.generation);
        assert_eq!(a.queue, b.queue);
        assert!(b.sequence > a.sequence);
        assert_eq!(b.sequence - a.sequence, 1);
    }
}
