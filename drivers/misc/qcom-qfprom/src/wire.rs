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
    /// GPU speed grade. linux: the holi tree's gpu_speed_bin cell. The vendor GPU
    /// driver refuses a value missing from its bin table. Zero is a real
    /// bin, and the fastest one, so never substitute it for an unknown.
    pub const GPU_SPEED_BIN: Cell = Cell::bits(0x6015, 1, 0, 8).unwrap();
    /// GPU gaming part. linux: the holi tree's gpu_gaming_bin cell. This is bit 21
    /// of [`FEAT_CONF8`].
    pub const GPU_GAMING_BIN: Cell = Cell::bits(0x6026, 1, 5, 1).unwrap();
    /// Feature configuration word 8.
    pub const FEAT_CONF8: Cell = Cell::bytes(0x6024, 4).unwrap();
    /// Feature configuration word 9.
    pub const FEAT_CONF9: Cell = Cell::bytes(0x6028, 4).unwrap();
    /// High-speed USB transmitter factory trim.
    pub const QUSB_HSTX: Cell = Cell::bits(0x268, 4, 25, 3).unwrap();
}
