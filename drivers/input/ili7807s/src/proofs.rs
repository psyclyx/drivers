use crate::{
    Coordinates,
    wire::{self, Resolution},
};
#[kani::proof]
fn address() {
    let addr: u32 = kani::any();
    let [prefix, cmd, x, y, z] = wire::header(addr);
    assert_eq!([prefix, cmd], [0x82, 0x25]);
    assert_eq!(u32::from_le_bytes([x, y, z, 0]), addr & 0xff_ffff);
}
#[kani::proof]
fn coordinates() {
    let b: [u8; 3] = kani::any();
    let size: (u16, u16) = kani::any();
    let (x, y) = Resolution::Standard.unpack(&b);
    assert_eq!(((x >> 8) << 4) | (y >> 8), u16::from(b[0]));
    assert_eq!(x as u8, b[1]);
    assert_eq!(y as u8, b[2]);
    if x < 2048 && y < 2048 && size.0 != 0 && size.1 != 0 {
        let (u, v) = Coordinates::Raw
            .point((x, y), Resolution::Standard, size)
            .unwrap();
        assert!(u < size.0 && v < size.1);
    }
}

#[kani::proof]
fn high_resolution() {
    let b: [u8; 4] = kani::any();
    let size: (u16, u16) = kani::any();
    let (x, y) = Resolution::High.unpack(&b);
    assert_eq!(
        [x.to_be_bytes(), y.to_be_bytes()],
        [[b[0], b[1]], [b[2], b[3]]]
    );
    if x < 8192 && y < 8192 && size.0 != 0 && size.1 != 0 {
        let (u, v) = Coordinates::Raw
            .point((x, y), Resolution::High, size)
            .unwrap();
        assert!(u < size.0 && v < size.1);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn wake_layout() {
    // The trailing gesture trace is opaque. Only the prefix through
    // the score (byte 46 at high resolution) is ever inspected.
    let b: [u8; 47] = kani::any();
    let res = if kani::any() {
        Resolution::Standard
    } else {
        Resolution::High
    };
    let report = wire::wake(&b, res, Coordinates::Pixels, (1, 1)).unwrap();
    let wire::Report::Gesture(g) = report else {
        unreachable!()
    };
    assert_eq!(g.code, b[1]);
    assert_eq!(
        g.score,
        Some(if res == Resolution::Standard {
            b[36]
        } else {
            b[46]
        })
    );
    if g.code == 0x58 {
        assert_eq!(g.start, g.end);
    }
    assert_eq!(g.clockwise.is_some(), g.code == 0x69);
}
