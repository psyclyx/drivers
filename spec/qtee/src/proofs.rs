//! Header and payload geometry.
use crate::{Buffer, Class, Counts, Kind, Object, Role};
#[kani::proof]
fn object_indices_round_trip() {
    let server: u16 = kani::any();
    let index: u16 = kani::any();
    if let Ok(id) = Object::host(server, index) {
        assert!(index < 32768 && id.local());
        assert_eq!(id.role(), Role::Host { server, index });
    } else {
        assert!(index >= 32768)
    }
}
#[kani::proof]
fn counts_are_independently_bounded() {
    let raw: u32 = kani::any();
    if let Ok(c) = Counts::parse(raw) {
        assert_eq!(c.raw(), raw);
        assert_eq!(c, Counts::packed(raw as u16));
        assert!(c.total() <= 60);
        assert_eq!(c.count(Class::Output), (raw as usize >> 4) & 15);
        assert_eq!(c.payload(Kind::Direct), c.payload(Kind::Callback));
        assert!(c.payload(Kind::Direct) <= 496);
        assert_eq!(c.payload(Kind::Direct) % 8, 0);
    } else {
        assert!(raw > 65535)
    }
}
#[kani::proof]
fn argument_index_in_bounds() {
    let c = Counts::parse(kani::any::<u16>() as u32).unwrap();
    let index = kani::any::<usize>();
    let class = match kani::any::<u8>() {
        0 => Class::Input,
        1 => Class::Output,
        2 => Class::Object,
        _ => Class::Returned,
    };
    if let Ok(i) = c.index(class, index) {
        assert!(i < c.total());
        assert_eq!(i - c.first(class), index);
    } else {
        assert!(index >= c.count(class))
    }
}
#[kani::proof]
fn payload_alignment_never_wraps() {
    let b = Buffer {
        offset: kani::any(),
        size: kani::any(),
    };
    let end = u64::from(b.offset) + u64::from(b.size);
    if let Ok(next) = b.next() {
        assert!(next % 8 == 0);
        assert!(u64::from(next) >= end && u64::from(next) - end < 8);
    } else {
        assert!(end > 0xffff_fff8)
    }
}
#[kani::proof]
fn release_array_padding() {
    let count: u32 = kani::any();
    if let Ok(span) = crate::release::span(count) {
        let used = count as usize * 4 + 12;
        assert!(span >= used && span - used < 8 && span % 8 == 0)
    }
}

#[kani::proof]
fn qsee_layout_is_disjoint_and_aligned() {
    use crate::app::{Format, Layout};
    let request: u32 = kani::any();
    let response: u32 = kani::any();
    let format = if kani::any() {
        Format::Padded
    } else {
        Format::Exact
    };
    if let Ok(layout) = Layout::plan(format, request, response) {
        let send = layout.request();
        let recv = layout.response();
        assert!(request >= 4 && response != 0 && send.size >= request && recv.size >= response);
        assert!(send.size <= recv.offset);
        assert_eq!(recv.offset % 64, 0);
        assert_eq!(layout.used() % 64, 0);
        assert!(recv.offset + recv.size <= layout.used());
        assert!(layout.used() - recv.offset - response < 64);
        assert!(recv.offset - request < 64);
    }
}
#[kani::proof]
fn qsee_legacy_buffer_never_wraps() {
    let base: u64 = kani::any();
    let len: u64 = kani::any();
    if crate::app::Width::Bits32.contains(base, len) {
        assert!(base > 0 && len > 0);
        assert!(base + len <= u64::from(u32::MAX));
        assert!((base as u32) + (len as u32) > base as u32);
    }
}
#[kani::proof]
fn qsee_lookup_cannot_accept_a_listener() {
    let words: [u64; 3] = kani::any();
    if let Ok(crate::app::Response::Success(details)) = crate::app::Response::parse(words) {
        if let Ok(id) = details.application(false) {
            assert_eq!(words[0], 0);
            assert_eq!(words[1], 0xee01);
            assert!(id != 0);
            assert_eq!(words[2] as u32, id);
        }
    }
}
