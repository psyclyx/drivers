//! Checked byte ranges and Holi fuse geometry.
use core::ops::Range;
/// Return an addressable range without wrapping a caller-supplied length.
pub fn range(span: u32, offset: u32, len: usize) -> Option<Range<usize>> {
    let end = offset.checked_add(u32::try_from(len).ok()?)?;
    (end <= span).then_some(offset as usize..end as usize)
}
/// Silicon fields from holi.dtsi and holi-usb.dtsi. Offsets assume
/// the start of the full corrected region.
pub mod holi {
    use nvmem::Cell;
    /// Size of the corrected CPU-visible aperture.
    pub const SPAN: u32 = 0x7000;
    /// Audio DSP variant crosses a byte boundary.
    pub const ADSP_VARIANT: Cell = Cell::bits(0x1e6, 2, 6, 4).unwrap();
    /// Feature configuration word 8.
    pub const FEAT_CONF8: Cell = Cell::bytes(0x6024, 4).unwrap();
    /// Feature configuration word 9.
    pub const FEAT_CONF9: Cell = Cell::bytes(0x6028, 4).unwrap();
    /// High-speed USB transmitter factory trim.
    pub const QUSB_HSTX: Cell = Cell::bits(0x268, 4, 25, 3).unwrap();
}
