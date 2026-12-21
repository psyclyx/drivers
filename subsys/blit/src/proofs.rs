//! Symbolic address, sampling, stride and lease invariants.
use crate::{Access, Error, Image, Layout, Rect, Storage, image::resolve, queue::Claims};
use hw::{BusAddr, Segment};

#[kani::proof]
fn checked_intervals() {
    let base: u64 = kani::any();
    let len: u32 = kani::any();
    let off: u32 = kani::any();
    let bytes: u32 = kani::any();
    let shift: u8 = kani::any();
    kani::assume(shift < 32);
    let align = 1u32 << shift;
    let result = resolve(Segment::new(BusAddr(base), len), off, bytes, align);
    let full = u128::from(base) + u128::from(len);
    let begin = u128::from(base) + u128::from(off);
    let end = begin + u128::from(bytes);
    let valid = full <= u128::from(u64::MAX)
        && bytes != 0
        && end <= full
        && begin & u128::from(align - 1) == 0;
    assert_eq!(result.is_ok(), valid);
    if let Ok(s) = result {
        assert_eq!(u128::from(s.addr.0), begin);
        assert_eq!(u128::from(s.end()), end);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn accepted_crop_is_even_and_bounded() {
    let width: u32 = kani::any();
    let height: u32 = kani::any();
    let crop = Rect {
        x1: kani::any(),
        y1: kani::any(),
        x2: kani::any(),
        y2: kani::any(),
    };
    let image = Image {
        format: (),
        width,
        height,
        crop,
        storage: Storage::one(0),
    };
    if image.check(16384, (2, 2)).is_ok() {
        assert!(width <= 16384 && height <= 16384);
        assert!(crop.x1 >= 0 && crop.y1 >= 0);
        assert!(crop.width() > 0 && crop.height() > 0);
        assert!(crop.x2.cast_unsigned() <= width && crop.y2.cast_unsigned() <= height);
        assert_eq!(
            (width
                | height
                | crop.width()
                | crop.height()
                | crop.x1.cast_unsigned()
                | crop.y1.cast_unsigned())
                & 1,
            0
        );
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn padded_pair() {
    let first: u32 = kani::any();
    let second: u32 = kani::any();
    kani::assume(first != 0 && second != 0);
    let plan = Layout::sequential([0; 4], [first, 0, second, 0], [1, 0, 4096, 0]);
    let aligned = u64::from(first).next_multiple_of(4096);
    let required = aligned + u64::from(second);
    assert_eq!(plan.is_ok(), required <= u64::from(u32::MAX));
    if let Ok(layout) = plan {
        assert!(layout.check().is_ok());
        assert_eq!(layout.offsets[0], 0);
        assert_eq!(u64::from(layout.offsets[2]), aligned);
        assert_eq!(u64::from(layout.total), required);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn two_planes_cannot_intersect() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let x: u32 = kani::any();
    let y: u32 = kani::any();
    kani::assume(x != 0 && y != 0);
    let total: u32 = kani::any();
    let layout = Layout {
        pitch: [0; 4],
        offsets: [a, b, 0, 0],
        bytes: [x, y, 0, 0],
        align: [4; 4],
        total,
    };
    let end_a = u64::from(a) + u64::from(x);
    let end_b = u64::from(b) + u64::from(y);
    let valid = end_a <= u64::from(total)
        && end_b <= u64::from(total)
        && (end_a <= u64::from(b) || end_b <= u64::from(a));
    assert_eq!(layout.check().is_ok(), valid);
}
#[kani::proof]
fn conflicting_access_preserves_prior_bindings() {
    let busy = Claims {
        readers: kani::any(),
        writers: kani::any(),
    };
    let mut job = Claims {
        readers: kani::any(),
        writers: kani::any(),
    };
    kani::assume(job.readers & job.writers == 0);
    let old = job;
    let m: u64 = kani::any();
    let write: bool = kani::any();
    let result = job.add(busy, m, if write { Access::Write } else { Access::Read });
    if m & busy.writers != 0 || write && m & busy.readers != 0 {
        assert_eq!(result, Err(Error::Busy));
    } else if m & old.writers != 0 || write && m & old.readers != 0 {
        assert_eq!(result, Err(Error::Overlap));
    } else {
        assert!(result.is_ok());
    }
    if result.is_err() {
        assert_eq!(old, job);
    } else {
        assert_eq!(job.readers & job.writers, 0);
        assert_eq!(job.readers | job.writers, old.readers | old.writers | m);
    }
}
#[kani::proof]
fn concurrent_input_lease() {
    let busy = Claims {
        readers: kani::any(),
        writers: 0,
    };
    let mut job = Claims::default();
    let m: u64 = kani::any();
    assert!(job.add(busy, m, Access::Read).is_ok());
    assert!(job.add(busy, m, Access::Read).is_ok());
    let write: u64 = kani::any();
    assert_eq!(
        job.add(busy, write, Access::Write).is_ok(),
        write & (busy.readers | m) == 0
    );
}

#[kani::proof]
#[kani::unwind(4)]
fn live_stream_preserves_slots_without_dma() {
    use crate::{Address, Pool};
    use hw::{NopHal, dma::HostDma};
    let mut stream = Pool::<HostDma<[u8; 1]>, 0, 2>::for_stream([], 0).unwrap();
    let slot = usize::from(kani::any::<bool>());
    let mut plan = stream.plan(slot).unwrap();
    assert_eq!(
        plan.bind(Address::base(kani::any()), 1, 1, Access::Write),
        Err(Error::Index)
    );
    let ticket = plan.publish(&NopHal);
    assert!(stream.active(ticket));
    assert!(stream.plan(slot).is_err());
    assert_eq!(stream.pending(), 1 << slot);
    assert_eq!(stream.client().busy(), 0);
    assert!(stream.complete(&NopHal, ticket).is_ok());
    assert!(!stream.active(ticket));
    assert_eq!(stream.pending(), 0);
}

#[kani::proof]
#[kani::unwind(5)]
fn device_input_views_stay_inside_the_sole_reader() {
    use crate::{Address, Pool};
    use hw::{DmaBuffer, NopHal, dma::HostDma};
    let mut p = Pool::<_, 1, 1>::new([HostDma::new([0u8; 32], BusAddr(256))], 4095).unwrap();
    let mut plan = p.plan(0).unwrap();
    let reader = kani::any::<bool>();
    plan.bind(
        Address::base(0),
        32,
        1,
        if reader { Access::Read } else { Access::Write },
    )
    .unwrap();
    let ticket = plan.publish(&NopHal);
    let id: u8 = kani::any();
    let offset: u32 = kani::any();
    let len: u32 = kani::any();
    let result = p.input_view(ticket, Address::new(id, offset), len);
    assert_eq!(
        result.is_ok(),
        reader && id == 0 && len > 0 && u64::from(offset) + u64::from(len) <= 32
    );
    if let Ok(view) = result {
        assert_eq!(view.len(), len as usize);
        assert_eq!(view.bus_addr(), BusAddr(256 + u64::from(offset)));
    }
}

#[kani::proof]
fn every_bound_layer_has_uniform_protection() {
    let active: u64 = kani::any();
    let leases: u64 = kani::any();
    let allowed: bool = kani::any();
    let layer = crate::queue::protected(active, leases, allowed);
    if active & leases == 0 {
        assert_eq!(layer, Ok(false));
    } else if active & !leases != 0 || !allowed {
        assert_eq!(layer, Err(Error::Protection));
    } else {
        assert_eq!(layer, Ok(true));
    }
}
