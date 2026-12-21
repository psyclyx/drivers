use crate::wire;
#[kani::proof]
fn page_split() {
    let a: u32 = kani::any();
    let [cmd, h, l] = wire::page(a);
    assert_eq!(cmd, 255);
    assert_eq!(
        (u32::from(h) << 15) | (u32::from(l) << 7) | (a & 127),
        a & 0x7f_ffff
    );
}
#[kani::proof]
fn point_fields() {
    let b: [u8; 6] = kani::any();
    if let Some((slot, c)) = wire::point(b, kani::any()) {
        assert!(slot < 10);
        assert!(c.x < 4096 && c.y < 4096);
        assert!((1..=1000).contains(&c.pressure));
        assert_eq!(((c.x as u8) << 4) | ((c.y as u8) & 15), b[3]);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn wake_coordinates() {
    let bytes: [u8; wire::LENGTH] = kani::any();
    if let Ok(wire::Report::Gesture(g)) = wire::path(&bytes) {
        assert!(!(1..=10).contains(&g.code));
        assert!(g.start.0 < 4096 && g.start.1 < 4096);
        assert!(g.end.0 < 4096 && g.end.1 < 4096);
        for p in g.points.into_iter().flatten() {
            assert!(p.0 < 4096 && p.1 < 4096);
        }
    }
}
#[kani::proof]
fn display_recovery_flags() {
    let flags: u8 = kani::any();
    let crc = crate::Crc {
        flags,
        instruction: kani::any(),
        data: kani::any(),
    };
    assert_eq!(
        crc.display_recovery(),
        flags == 0xfe || (flags & 1 != 0 && flags & 4 != 0)
    );
}
