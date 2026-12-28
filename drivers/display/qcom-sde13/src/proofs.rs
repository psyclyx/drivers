//! Arithmetic of blend factors and register masks.
use crate::{
    Fill, Pipe,
    mixer::{Color, Factors, half},
    pipe::fetching,
};
use scanout::{Alpha, Blend, Rect};

#[kani::proof]
fn factors() {
    let opacity: u8 = kani::any();
    let alpha = match kani::any::<u8>() {
        0 => Alpha::Opaque,
        1 => Alpha::Premultiplied,
        _ => Alpha::Coverage,
    };
    let f = Factors::calculate(Blend { alpha, opacity });
    let (fg, bg) = (f.alpha >> 16, f.alpha & 0xffff);
    assert!(fg <= 0x3ff && bg <= 0x3ff);
    assert_eq!(fg == 0x3ff, opacity == 255);
    assert_eq!(fg == 0, opacity == 0);
    if alpha == Alpha::Opaque {
        assert_eq!(fg + bg, 0x3ff);
    } else if opacity != 255 {
        assert_eq!(fg, bg);
    }
    // The dim and output alpha bits belong to the mixer.
    assert_eq!(f.op & !0x1fff, 0);
}

/// Every pipe has its own flush bit and bus client, apart from the bits
/// of CTL itself, the mixers and the encoder.
#[kani::proof]
fn pipe_masks() {
    let [a, b]: [usize; 2] = kani::any();
    kani::assume(a < 6 && b < 6 && a != b);
    let (a, b) = (Pipe::ALL[a], Pipe::ALL[b]);
    assert_eq!(a.flush() & b.flush(), 0);
    assert_ne!(a.client(), b.client());
    assert_eq!(a.flush() & (1 << 31 | 1 << 22 | 1 << 17 | 3 << 6), 0);
    assert!(a.client() < 16);
}

/// A drain covers the clients of every fetching pipe and no other.
#[kani::proof]
#[kani::unwind(8)]
fn drain_mask() {
    let active: u32 = kani::any();
    let clients = fetching(active);
    assert_eq!(clients >> 16, 0);
    assert_eq!(clients.count_ones(), (active & 0x000f_003f).count_ones());
}

/// The halves of a fill cover the same columns as the whole fill.
#[kani::proof]
fn split_fill() {
    let [x, y, w, h]: [u16; 4] = kani::any();
    let [px, py]: [u16; 2] = kani::any();
    let width: u16 = kani::any();
    kani::assume(width <= 2560 && width > 0);
    let bounds = Rect::from_size(u32::from(width) * 2, 4096);
    kani::assume(w > 0 && h > 0);
    kani::assume(u32::from(x) + u32::from(w) <= u32::from(width) * 2);
    kani::assume(u32::from(y) + u32::from(h) <= 4096);
    kani::assume(px < width * 2 && py < 4096);
    let rect = Rect::new(i32::from(x), i32::from(y), u32::from(w), u32::from(h));
    let exterior: bool = kani::any();
    let fill = Fill {
        stage: 0,
        rect,
        color: Color::BLACK,
        exterior,
    };
    let inside = |r: Rect, x: i32, y: i32| x >= r.x1 && x < r.x2 && y >= r.y1 && y < r.y2;
    let side = usize::from(px >= width);
    let (x, y) = (i32::from(px), i32::from(py));
    let drawn = fill
        .half(half(bounds, side))
        .is_some_and(|(r, out)| inside(r, x - side as i32 * i32::from(width), y) != out);
    assert_eq!(drawn, inside(rect, x, y) != exterior);
}
