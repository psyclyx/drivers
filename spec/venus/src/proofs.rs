//! Arithmetic and aperture proofs.
use crate::{Grid, Layout, Tile, base};
use hw::{BusAddr, Segment};
#[kani::proof]
fn interlace_envelope() {
    let w: u32 = kani::any();
    let h: u32 = kani::any();
    let enabled = Layout::Ubwc(Tile::Nv12).can_interlace(w, h);
    if enabled {
        assert!(w <= 1920 && h <= 1920 && w > 0 && h > 0);
        assert!(w * h <= 1920 * 1088 + 255);
    }
    assert!(!Layout::Tiled(Tile::Nv12).can_interlace(w, h));
}
#[kani::proof]
fn stride_packing() {
    let w: u32 = kani::any();
    kani::assume(w >= 1 && w <= 16384);
    let (stride, _, _, _, _) = Layout::Ubwc(Tile::Tp10).geometry(w);
    assert!(stride % 256 == 0);
    assert!(3 * stride / 4 >= w && 3 * stride / 4 - w < 192);
}
#[kani::proof]
fn aperture() {
    let address: u64 = kani::any();
    let length: u32 = kani::any();
    let n: u32 = kani::any();
    let result = base(Segment::new(BusAddr(address), length), n);
    let fits = address <= u64::from(u32::MAX) && address + u64::from(length) <= 1u64 << 32;
    assert_eq!(
        result.is_ok(),
        fits && address % 4096 == 0 && n > 0 && n <= length
    );
}
#[kani::proof]
#[kani::unwind(4)]
fn tiled_capacity() {
    let width: u16 = kani::any();
    let height: u16 = kani::any();
    let layout = Layout::Ubwc(Tile::Nv12);
    if let Ok(grid) = Grid::calculate(layout, width.into(), height.into()) {
        assert!(grid.total % 4096 == 0 && grid.total <= 512 * 1024 * 1024);
        assert!(grid.pitch[0] == grid.pitch[1] && grid.pitch[2] == grid.pitch[3]);
        assert_eq!(grid.offsets[2], 0);
        assert_eq!(grid.offsets[0], grid.bytes[2]);
        assert_eq!(grid.offsets[3], grid.offsets[0] + grid.bytes[0]);
        assert_eq!(grid.offsets[1] + grid.bytes[1], grid.total);
    }
}
