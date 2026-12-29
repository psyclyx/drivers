//! Checked byte ranges and Holi fuse geometry.
use core::ops::Range;
/// Return an addressable range without wrapping a caller-supplied length.
pub fn range(span: u32, offset: u32, len: usize) -> Option<Range<usize>> {
    let end = offset.checked_add(u32::try_from(len).ok()?)?;
    (end <= span).then_some(offset as usize..end as usize)
}
/// Whether an interval touches a hole. linux: nvmem_reg_read_with_keepouts.
pub fn blocked(keepout: &[(u32, u32)], range: &Range<usize>) -> bool {
    keepout
        .iter()
        .any(|&(start, end)| range.start < end as usize && (start as usize) < range.end)
}
/// Silicon fields of SM8850 from the `qcom,canoe-qfprom` node. Offsets
/// assume the start of `qfprom@221c8000`.
pub mod canoe {
    use nvmem::Cell;
    /// Size of the corrected window.
    pub const SPAN: u32 = 0x1000;
    /// Start and end of areas the CPU must not read.
    /// linux: drivers/nvmem/qfprom.c, canoe_qfprom_keepout.
    pub const KEEPOUT: &[(u32, u32)] = &[
        (0x020, 0x024),
        (0x028, 0x030),
        (0x034, 0x040),
        (0x058, 0x060),
        (0x068, 0x070),
        (0x090, 0x100),
        (0x150, 0x200),
        (0x238, 0x300),
        (0x330, 0x400),
        (0x4e0, 0x500),
        (0x550, 0x600),
        (0x608, 0x610),
        (0x618, 0x630),
        (0x638, 0x700),
        (0x738, 0x73c),
        (0x74c, 0x770),
        (0x900, 0x948),
        (0x950, 0x958),
        (0xbf0, 0xcf0),
        (0xed0, 0x1000),
    ];
    /// GPU debug bus fuse.
    pub const GPU_DEBUG_BUS_BIN: Cell = Cell::bits(0x73, 1, 1, 1).unwrap();
    /// GPU speed grade.
    pub const GPU_SPEED_BIN: Cell = Cell::bits(0x142, 2, 3, 9).unwrap();
    /// Display part.
    pub const DISPLAY: Cell = Cell::bytes(0x144, 4).unwrap();
    /// Spread spectrum settings.
    pub const SSIP_CONFIG: Cell = Cell::bytes(0x148, 4).unwrap();
    /// Secure world debugging allowed.
    pub const TZ_DEBUG: Cell = Cell::bits(0x781, 1, 2, 1).unwrap();
    /// Debug bus allowed.
    pub const DEBUG_BUS: Cell = Cell::bits(0x783, 1, 1, 1).unwrap();
    /// Non-invasive GPU debugging allowed.
    pub const GPU_NIDEN: Cell = Cell::bits(0x783, 1, 6, 1).unwrap();
    /// Voltage regulation fuse of the graphics rail.
    pub const CPR_GFX: Cell = Cell::bits(0x9dc, 2, 6, 4).unwrap();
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
