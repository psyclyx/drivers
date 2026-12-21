//! Lane, crop, filter and fault classification invariants.
use crate::{Capture, Config, Crop, Header, Output, Path, Receiver, Route};
use csi2::{DataType, Lanes, PacketId, Phy, Raw};

#[kani::proof]
fn crop_inclusive_bounds() {
    let left: u16 = kani::any();
    let width: u16 = kani::any();
    let crop = Crop {
        left,
        width,
        top: 0,
        height: 1,
        early_eof: kani::any(),
    };
    let result = crop.words();
    assert_eq!(
        result.is_ok(),
        width != 0 && u32::from(left) + u32::from(width) <= 65536
    );
    if let Ok([x, y]) = result {
        assert_eq!(x as u16, left);
        assert_eq!((x >> 16) + 1, u32::from(left) + u32::from(width));
        assert_eq!(y, 0);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn physical_input_fields() {
    let phy = if kani::any() { Phy::Dphy } else { Phy::Cphy };
    let order: [u8; 4] = kani::any();
    let count: usize = kani::any();
    kani::assume(count <= 4);
    if let Some(lanes) = Lanes::new(phy, &order[..count]) {
        let index: u8 = kani::any();
        let result = Config::new(index, lanes).receiver();
        assert_eq!(result.is_ok(), index < 4);
        if let Ok(v) = result {
            assert_eq!((v & 3) + 1, count as u32);
            assert_eq!((v >> 4) & 0xffff, u32::from(lanes.assignment()));
            assert_eq!((v >> 20) & 7, u32::from(index) + 1);
            assert_eq!(v >> 24, u32::from(phy == Phy::Cphy));
        }
    }
}

#[kani::proof]
fn channel_and_format_never_overlap() {
    let vc: u8 = kani::any();
    let dt: u8 = kani::any();
    let cid: u8 = kani::any();
    if let Some(dt) = DataType::new(dt)
        && let Some(id) = PacketId::new(vc, dt)
    {
        let route = Route::new(id, Output::Packed);
        let p = route.program(Path::Rdi2, cid);
        assert_eq!(p.is_ok(), cid < 4 && vc < 4 && !dt.short());
        if let Ok(word) = p {
            assert_eq!(word.cid(), cid);
            assert_eq!((word.cfg >> 16) as u8, id.di());
            assert_eq!((word.cfg >> 12) & 15, 15);
            assert_eq!(word.cfg >> 31, 1);
        }
    }
}

#[kani::proof]
fn three_capture_slots() {
    let a = PacketId::new(kani::any::<u8>() & 3, Raw::Bits10.dt()).unwrap();
    let b = PacketId::new(kani::any::<u8>() & 3, Raw::Bits12.dt()).unwrap();
    let vc = kani::any::<u8>() & 3;
    let cap = Capture {
        long: Some(a),
        short: Some(vc),
        trio: Some(b),
    };
    let (v, mask) = cap.words(Phy::Cphy).unwrap();
    assert_eq!((v >> 4) as u8, a.di());
    assert_eq!(((v >> 12) & 3) as u8, vc);
    assert_eq!((v >> 14) as u8, b.di());
    assert_eq!(v & 7, 7);
    assert_eq!(mask.0, 7 << 8);
}

#[kani::proof]
fn capture_header_fields() {
    let word: u32 = kani::any();
    let h = Header::from_word(word);
    assert_eq!(h.data, word as u16);
    assert_eq!(u32::from(h.dt()), (word >> 16) & 63);
    assert_eq!(u32::from(h.vc()), (word >> 22) & 3);
}

#[kani::proof]
fn fault_budget_never_wraps() {
    let events = Receiver(kani::any());
    let count: u16 = kani::any();
    let limit: u8 = kani::any();
    let (total, fatal) = events.classify(count, limit);
    assert!(total >= count);
    assert_eq!(fatal, total > u16::from(limit) || events.0 & 0x78000 != 0);
}
