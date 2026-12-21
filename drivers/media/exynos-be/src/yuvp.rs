//! YUVP 1.1 noise reduction, RGB correction, dynamic range and sharpening.
//!
//! linux: `is-hw-yuvp-v1_1.c`, `__is_hw_yuvp_get_input_dva` and
//! `__is_hw_yuvp_set_path`. Full frames use equal-pitch 4:2:2 and
//! independent byte-addressed statistics planes. The second output
//! that bypasses color correction is disabled, as in
//! `is-hw-api-yuvp-v1_1.c`, `yuvp_hw_s_coutfifo`.

use crate::{
    Image, Input, Invalid, Output, Plane, Result, Size, Table, Unsupported,
    dma::{Channels, Resolver},
    program::{fifo, paths},
    regs::yuvp as r,
    tuning,
};
use blit::{Access, Address};
use hw::Reg;
use pablo_cmdq::{self as q, Paths, Sink};

pub(crate) const GATES: &[Reg<u32>] = &[
    r::READ,
    r::READ.at(1, 0x200),
    r::SEGMENT,
    r::DRC,
    r::DRC.at(1, 0x200),
    r::HIST,
    r::WRITE,
    r::WRITE.at(1, 0x200),
];

hw::flags! {
    /// Content-aware processing stages sharing one segmentation map.
    pub struct Consumers(u32) {
        /// Luma and chroma noise reduction.
        NOISE=0,"YUVP_DEMUX_SEGCONF_YUVNR";
        /// Color correction matrix.
        COLOR=1,"YUVP_DEMUX_SEGCONF_CCM";
        /// Sharpness enhancement.
        SHARPEN=2,"YUVP_DEMUX_SEGCONF_SHARPEN";
    }
}

/// Segmentation confidence map with one byte per entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segmentation {
    /// Base of the map.
    pub at: Address,
    /// Entries per row.
    pub width: u16,
    /// Number of rows.
    pub rows: u16,
    /// At least one stage must consume the map.
    pub consumers: Consumers,
}

impl Segmentation {
    /// Shape consumed by SEG RDMA. There is no row padding.
    pub fn plane(self) -> Result<Plane> {
        if self.consumers.is_empty() || self.consumers.0 & !7 != 0 {
            return Err(Invalid::Route.into());
        }
        packed(u32::from(self.width), self.rows)
    }
}

/// Local dynamic range distribution. Each cell occupies four bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Distribution {
    /// Base of the shared distribution grid.
    pub at: Address,
    /// Cells per row.
    pub columns: u16,
    /// Number of rows.
    pub rows: u16,
    /// Route the same grid to both readers.
    pub dual: bool,
}

impl Distribution {
    /// Shape consumed by each DRC reader.
    pub fn plane(self) -> Result<Plane> {
        if self.columns >= 512 || self.rows >= 512 {
            return Err(Invalid::Geometry.into());
        }
        packed(u32::from(self.columns) * 4, self.rows)
    }
}

/// Histograms for contrast-limited adaptive histogram equalization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Histogram {
    /// Base of the first histogram.
    pub at: Address,
    /// Vertical grid count from the caller's CLAHE tuning.
    pub rows: u16,
}

impl Histogram {
    /// Histogram reader always fetches 1024 bytes per grid row.
    pub fn plane(self) -> Result<Plane> {
        packed(1024, self.rows)
    }
}

fn packed(width: u32, rows: u16) -> Result<Plane> {
    if width == 0 || !(1..16384).contains(&rows) {
        return Err(Invalid::Geometry.into());
    }
    Ok(Plane::bytes_per_line(width, u32::from(rows), true))
}

/// One YUVP transfer. Algorithm tuning must agree with all supplied maps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Active dimensions.
    pub size: Size,
    /// Live input or two memory planes.
    pub input: Input,
    /// YUV 4:2:2 destination.
    pub output: Output,
    /// Optional confidence map shared by up to three processing stages.
    pub segmentation: Option<Segmentation>,
    /// Optional local dynamic range control.
    pub drc: Option<Distribution>,
    /// Optional local histogram equalization.
    pub histogram: Option<Histogram>,
}

impl Frame {
    /// Select input and output with all processing stages initially bypassed.
    pub const fn new(size: Size, input: Input, output: Output) -> Self {
        Self {
            size,
            input,
            output,
            segmentation: None,
            drc: None,
            histogram: None,
        }
    }

    pub(crate) fn bind(&self, channels: &mut Channels, plan: &mut impl Resolver) -> Result<Paths> {
        let mut pair = |image: Option<Image>, gate, access| -> Result<()> {
            if let Some(image) = image {
                if image.packing.precision() > 10 {
                    return Err(Unsupported::Format.into());
                }
                channels.pair(plan, gate, self.size, image, access)?;
            }
            Ok(())
        };
        pair(self.input.image(), r::READ, Access::Read)?;
        pair(self.output.image(), r::WRITE, Access::Write)?;
        if let Some(s) = self.segmentation {
            channels.plane(plan, r::SEGMENT, s.at, s.plane()?, Access::Read)?;
        }
        if let Some(d) = self.drc {
            for i in 0..=usize::from(d.dual) {
                channels.plane(plan, r::DRC.at(i, 0x200), d.at, d.plane()?, Access::Read)?;
            }
        }
        if let Some(h) = self.histogram {
            channels.plane(plan, r::HIST, h.at, h.plane()?, Access::Read)?;
        }
        Ok(paths(self.input.live(), self.output.live()))
    }

    pub(crate) fn program(&self, out: &mut impl Sink, tables: &[Table<'_>]) -> q::Result<()> {
        let live = self.output.live();
        fifo(out, self.input.live(), live, 0x1b, 0x38, 45)?;
        out.write(r::AUX_OUTPUT, 0)?;
        out.write(r::AUX_CONFIG, 0x28)?;
        out.write(r::AUX_INTERVAL, 45)?;
        out.write(r::SIZE, self.size.packed())?;
        out.write(r::MUX, u32::from(!self.input.live()))?;
        let seg = self.segmentation.map_or(Consumers::NONE, |m| m.consumers);
        let mask = u32::from(live)
            | (u32::from(self.output.image().is_some()) << 1)
            | (1 << 8)
            | (seg.0 << 16);
        out.write(r::DEMUX, mask)?;
        out.consecutive(r::CROP, &[1, 0, self.size.packed()])?;
        for reg in [
            r::DTP_BYPASS,
            r::NR_BYPASS,
            r::DITHER_BYPASS,
            r::CLAHE_BYPASS,
            r::INVERSE,
            r::DEGAMMA_BYPASS,
            r::GAMMA_BYPASS,
            r::OETF_BYPASS,
            r::CCM_BYPASS,
            r::PRC_BYPASS,
            r::SHARPEN_BYPASS,
            r::DIST_BYPASS,
            r::TMC_BYPASS,
        ] {
            out.write(reg, 1)?;
        }
        tuning::emit(out, tables)?;
        for (consumer, reg, bit, bypass) in [
            (Consumers::NOISE, r::NR_SEG, 0, r::NR_BYPASS),
            (Consumers::COLOR, r::CCM_SEG, 0, r::CCM_BYPASS),
            (Consumers::SHARPEN, r::SHARPEN_SEG, 2, r::SHARPEN_BYPASS),
        ] {
            let enabled = seg.contains(consumer);
            let fields = tuning::value(tables, reg) & !(1 << bit);
            out.write(reg, fields | (u32::from(enabled) << bit))?;
            if enabled {
                out.write(bypass, 0)?;
            }
        }
        out.write(r::CLAHE_BYPASS, u32::from(self.histogram.is_none()))?;
        out.consecutive(r::CLAHE_SIZE, &[self.size.reversed(), 0, 0])?;
        out.write(r::DIST_STRIP, 0)?;
        out.write(r::TMC_STRIP, 0)?;
        let bypass = u32::from(self.drc.is_none());
        out.write(r::DIST_BYPASS, bypass)?;
        out.write(r::TMC_BYPASS, bypass)?;
        if let Some(d) = self.drc {
            out.consecutive(r::GRID, &[u32::from(d.columns), u32::from(d.rows)])?;
            out.write(r::GRID_COUNT, 1 + u32::from(d.dual))?;
        }
        Ok(())
    }
}
