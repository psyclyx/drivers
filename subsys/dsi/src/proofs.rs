use crate::{Channel, Client, Flags, link::Lanes, ty};
#[kani::proof]
fn header() {
    let value = kani::any();
    if let Some(channel) = Channel::new(value) {
        let client = Client {
            channel,
            flags: Flags::LP,
        };
        let bytes: [u8; 2] = kani::any();
        let msg = client.command(&bytes);
        let header = msg.header(0).unwrap();
        assert_eq!(header.id >> 6, value);
        assert_eq!(header.id & 0x3f, ty::DCS_PARAM);
        assert_eq!(header.data, bytes);
        assert!(!header.long);
    } else {
        assert!(value >= 4);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn pads() {
    if let Ok(lanes) = Lanes::new(kani::any()) {
        assert_eq!(lanes.mask(4), Ok(15));
        let count = kani::any();
        if let Ok(bits) = lanes.mask(count) {
            assert_eq!(bits.count_ones(), u32::from(count));
        }
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn damaged_response_is_rejected() {
    let Some(channel) = Channel::new(kani::any()) else {
        return;
    };
    let bit: u8 = kani::any();
    kani::assume(bit < 32);
    let data: u16 = kani::any();
    let short = (u32::from(data) << 8) | (u32::from(channel.index()) << 6) | 0x22;
    let head = short | (u32::from(crate::packet::ecc(short)) << 24);
    let bad = (head ^ (1 << bit)).to_le_bytes();
    assert_eq!(
        crate::Response::parse(&bad, channel, true),
        Err(crate::Error::Ecc)
    );
}

#[kani::proof]
fn porch_halve_refresh() {
    let total: u16 = kani::any();
    let doubled = crate::link::adjusted_total(total, 90, 45);
    assert_eq!(doubled, total.checked_mul(2));
    if let Some(lines) = doubled {
        assert_eq!(crate::link::adjusted_total(lines, 45, 90), Some(total));
    }
}

#[kani::proof]
fn inclusive_coordinates() {
    let r = fb::Rect {
        x1: kani::any(),
        x2: kani::any(),
        y1: kani::any(),
        y2: kani::any(),
    };
    if let Ok(window) = crate::Window::new(r) {
        let [op, a, b, c, d] = window.columns();
        assert_eq!(op, crate::dcs::COLUMN);
        assert_eq!(i32::from(u16::from_be_bytes([a, b])), r.x1);
        assert_eq!(i32::from(u16::from_be_bytes([c, d])) + 1, r.x2);
        let [op, a, b, c, d] = window.pages();
        assert_eq!(op, crate::dcs::PAGE);
        assert_eq!(i32::from(u16::from_be_bytes([a, b])), r.y1);
        assert_eq!(i32::from(u16::from_be_bytes([c, d])) + 1, r.y2);
        assert!(r.is_visible());
    } else {
        assert!(!r.is_visible() || r.x1 < 0 || r.y1 < 0 || r.x2 > 65536 || r.y2 > 65536);
    }
}
