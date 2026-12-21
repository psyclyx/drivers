//! Wire and aperture invariants.
use crate::{Format, Speed, Token, Window, wire};

#[kani::proof]
fn token_fields() {
    let raw: u32 = kani::any();
    if let Ok(token) = Token::decode(raw) {
        assert!(raw & 255 < 2);
        assert_eq!(token.encode(), raw);
        assert_eq!(token.card, (raw >> 16) as u16);
        assert_eq!(token.device, (raw >> 8) as u8);
    } else {
        assert!(raw & 255 > 1);
    }
}
#[kani::proof]
fn format_translation() {
    let raw: u32 = kani::any();
    if let Ok(fmt) = Format::decode(raw) {
        assert_eq!(fmt as u32, raw);
        assert!(fmt.pcm_mask().is_power_of_two());
        assert!((1..=4).contains(&fmt.width()));
    } else {
        assert!(raw >= 18);
    }
}
#[kani::proof]
fn interval_exponent() {
    let us: u32 = kani::any();
    let full: bool = kani::any();
    let speed = if full { Speed::Full } else { Speed::High };
    if let Ok(n) = wire::interval(speed, us) {
        let unit = if full { 1000 } else { 125 };
        assert!(n < 16);
        assert_eq!(us, unit << n);
    }
}
#[kani::proof]
fn aperture_end() {
    let base: u32 = kani::any();
    let slots: u16 = kani::any();
    let w = Window {
        base,
        page: 4096,
        sid: kani::any(),
    };
    if let Ok(end) = w.end(usize::from(slots)) {
        assert!(base != 0 && base % 4096 == 0);
        assert!(end <= 1 << 32);
        assert!(end < 1 << 32 || w.sid != u32::MAX);
        assert_eq!(end, u64::from(base) + (u64::from(slots) * 26 + 1) * 4096);
    }
}
#[kani::proof]
fn bounded_buffer() {
    let request: u32 = kani::any();
    let page = 4096;
    let bytes = Window {
        base: page,
        page,
        sid: 0,
    }
    .buffer_bytes(request)
    .unwrap();
    assert!(bytes % page == 0 && bytes >= page && bytes <= 24 * page);
    if request <= 24 * page {
        assert!(bytes >= request);
    } else {
        assert_eq!(bytes, 24 * page);
    }
}

#[kani::proof]
fn badd_clock_packet() {
    let interval: u8 = kani::any();
    let channels: u8 = kani::any();
    let subslot: u8 = kani::any();
    let full: bool = kani::any();
    let speed = if full { Speed::Full } else { Speed::High };
    let packet = crate::descriptor::nominal_payload(speed, interval, 48_000, channels, subslot);
    if interval == 0 || interval > 16 || channels == 0 || subslot == 0 || subslot > 4 {
        assert!(packet.is_err());
    } else {
        let per_period = if full { 48 } else { 6 };
        let bytes = (per_period * u32::from(channels) * u32::from(subslot)) << (interval - 1);
        assert_eq!(packet.unwrap(), bytes);
    }
}

#[kani::proof]
fn firmware_tagged_extent() {
    use crate::{Backing, mapping::Mapping};
    let sid: u32 = kani::any();
    let iova: u32 = kani::any();
    let len: u32 = kani::any();
    let mapping = Mapping {
        iova,
        backing: Backing {
            bus: hw::Segment::new(hw::BusAddr(0), len),
            physical: 0,
        },
    };
    if let Ok(base) = mapping.tagged(sid) {
        assert!(len > 0);
        assert_eq!(base >> 32, u64::from(sid));
        assert_eq!(base as u32, iova);
        assert_eq!((base + u64::from(len) - 1) >> 32, u64::from(sid));
    }
}
