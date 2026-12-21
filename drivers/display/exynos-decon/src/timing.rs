//! Data path validation, compressed widths and partial refresh.
//! linux: decon_reg_set_data_path, dsc_reg_config_control,
//! dsc_get_partial_update_info and decon_reg_set_partial_update.
use crate::{
    Error, Invalid, Result, Unsupported,
    regs::{
        BLD_BG_IMG_SIZE_PRI, DSC_CONTROL1, DSC_CONTROL3, DSC_PPS00_03, HW_TRIG_EN,
        HW_TRIG_MASK_DECON, OF_SIZE_0, OF_SIZE_1, OF_SIZE_2, OF_SPLIT_IDX, OF_SPLIT_SIZE,
        OF_TH_TYPE,
    },
};
use dsi::{Link, Traffic};
use hw::Mmio;
use scanout::Rect;
/// DECON instance and its primary SRAM allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Engine {
    /// First mixer, can split across two interfaces.
    Primary,
    /// Second mixer.
    Secondary,
    /// Third mixer with shared writeback SRAM.
    Auxiliary,
}

/// Endpoint assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// First DSIM.
    Dsi0,
    /// Second DSIM.
    Dsi1,
    /// Two DSIMs, first is main.
    Dual0,
    /// Two DSIMs, second is main.
    Dual1,
    /// DisplayPort interface zero.
    Dp0,
    /// DisplayPort interface one.
    Dp1,
    /// Standalone WDMA.
    Writeback,
}

impl Output {
    /// Both DSI links form a single display.
    #[must_use]
    pub const fn dual(self) -> bool {
        matches!(self, Self::Dual0 | Self::Dual1)
    }
    /// Routes to a DP interface.
    #[must_use]
    pub const fn dp(self) -> bool {
        matches!(self, Self::Dp0 | Self::Dp1)
    }
    /// Routes to one or both DSI hosts.
    #[must_use]
    pub const fn dsi(self) -> bool {
        self.dual() || matches!(self, Self::Dsi0 | Self::Dsi1)
    }
    pub(crate) const fn channel(self) -> usize {
        match self {
            Self::Dsi1 | Self::Dual1 | Self::Dp1 => 1,
            _ => 0,
        }
    }
}
/// Frame source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trigger {
    /// Continuous timing.
    Video,
    /// Host-triggered command mode.
    Software,
    /// First tearing-effect input.
    Te0,
    /// Second tearing-effect input.
    Te1,
    /// Third tearing-effect input.
    Te2,
}

impl Trigger {
    /// Initial trigger control with hardware requests masked.
    #[must_use]
    pub const fn control(self) -> u32 {
        let select = match self {
            Self::Te0 => 0,
            Self::Te1 => 1,
            Self::Te2 => 2,
            _ => 3,
        };
        (select << 24) | HW_TRIG_MASK_DECON | if select < 3 { HW_TRIG_EN } else { 0 }
    }
}
/// Active picture and routing supplied by the display owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Active pixels.
    pub width: u16,
    /// Active lines.
    pub height: u16,
    /// Nominal refresh in Hz.
    pub refresh: u32,
    /// Output endpoint.
    pub output: Output,
    /// Frame source.
    pub trigger: Trigger,
    /// DSC picture parameters shared with the receiver.
    pub compression: Option<dsc::Config>,
    /// Number of DSC engines.
    pub encoders: u8,
    /// Send ten bits per component to an uncompressed output.
    pub ten_bit: bool,
}

impl Timing {
    /// Use the same link parameters as a DSI host. For a split display
    /// supply the full logical mode.
    pub fn dsi(link: Link, output: Output, trigger: Trigger, encoders: u8) -> Result<Self> {
        link.validate()
            .map_err(|_| Error::Invalid(Invalid::Timing))?;
        if !output.dsi()
            || matches!(link.traffic, Traffic::Command) == matches!(trigger, Trigger::Video)
        {
            return Err(Error::Unsupported(Unsupported::Route));
        }
        if !matches!(link.format, dsi::Format::Rgb888) {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let t = Self {
            width: link.mode.hdisplay,
            height: link.mode.vdisplay,
            refresh: link.mode.vrefresh(),
            trigger,
            output,
            compression: link.compression,
            encoders,
            ten_bit: false,
        };
        t.validate(Engine::Primary)?;
        Ok(t)
    }
    /// Route an uncompressed progressive raster to a DisplayPort LINK.
    /// Use the same sink mode and component depth on both engines. The
    /// source separately checks link bandwidth against the pixel clock.
    pub fn displayport(mode: fb::Mode, output: Output, ten_bit: bool) -> Result<Self> {
        if !output.dp() {
            return Err(Error::Unsupported(Unsupported::Route));
        }
        if mode.interlace {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        // Reject rates above the 1000 Hz limit before converting the
        // refresh quotient to u32, even for malformed tiny totals.
        if !mode.valid_raster() || mode.clock_khz > u32::from(mode.htotal) * u32::from(mode.vtotal)
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let t = Self {
            width: mode.hdisplay,
            height: mode.vdisplay,
            refresh: mode.vrefresh(),
            output,
            trigger: Trigger::Video,
            compression: None,
            encoders: 0,
            ten_bit,
        };
        t.validate(Engine::Primary)?;
        Ok(t)
    }

    /// Full-frame destination.
    #[must_use]
    pub const fn bounds(self) -> Rect {
        Rect::from_size(self.width as u32, self.height as u32)
    }
    /// Validate endpoint, engine count and geometry.
    pub fn validate(&self, engine: Engine) -> Result<()> {
        if !(1..=8190).contains(&self.width)
            || !(1..=8190).contains(&self.height)
            || !(1..=1000).contains(&self.refresh)
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        if self.output.dual() && (engine != Engine::Primary || !self.width.is_multiple_of(2))
            || engine == Engine::Auxiliary && self.output.dsi()
            || self.output.dp() && self.trigger != Trigger::Video
            || self.output == Output::Writeback && self.trigger != Trigger::Software
        {
            return Err(Error::Unsupported(Unsupported::Route));
        }
        if let Some(cfg) = self.compression {
            let g = cfg.geometry;
            let slices = g
                .slices()
                .map_err(|_| Error::Invalid(Invalid::Compression))?;
            if !matches!(self.encoders, 1 | 2)
                || self.encoders == 2 && engine != Engine::Primary
                || self.output.dual() && self.encoders != 2
                || self.ten_bit
                || g.width != self.width
                || g.height != self.height
                || !matches!((self.encoders, slices), (1, 1 | 2) | (2, 2 | 4))
                || g.slice_width > 6141
                || dsc::Rate::compute(g).is_err()
            {
                return Err(Error::Invalid(Invalid::Compression));
            }
        } else if self.encoders != 0 {
            return Err(Error::Invalid(Invalid::Compression));
        }
        Ok(())
    }
    /// Routing field in DATA_PATH_CON_0.
    #[must_use]
    pub const fn route(self) -> u32 {
        let output = match self.output {
            Output::Dsi0 | Output::Dsi1 => 1,
            Output::Dual0 | Output::Dual1 => 3,
            Output::Dp0 | Output::Dp1 => 8,
            Output::Writeback => 4,
        };
        output
            | match self.encoders {
                1 => 0x10,
                2 => 0xb0,
                _ => 0,
            }
    }
}
/// One compressed slice in pairs of 24-bit output units.
#[must_use]
pub const fn compressed_width(width: u16) -> u32 {
    (width as u32).div_ceil(6) * 2
}
/// Early-wakeup timer using the 26 MHz reference clock.
#[must_use]
pub const fn wake_cycles(hz: u32, lead_us: u32) -> Option<u32> {
    if hz == 0 || 1_000_000 / hz <= lead_us {
        None
    } else {
        Some((1_000_000 / hz - lead_us) * 26)
    }
}
/// Mixer and output dimensions for one update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fifo {
    /// Uncompressed dimensions.
    pub size: u32,
    /// First FIFO width and height.
    pub primary: u32,
    /// Second FIFO width or zero.
    pub secondary: u32,
    /// Compressed slice width and height.
    pub slice: u32,
    /// DSC_CONTROL1 per encoder.
    pub control: [u32; 2],
    /// DSC_CONTROL3.
    pub groups: u32,
}

impl Fifo {
    /// Compute a frame or slice-aligned command-mode region.
    pub fn calculate(engine: Engine, timing: &Timing, region: Rect) -> Result<Self> {
        Self::plan(engine, timing, region, false)
    }
    /// Dimensions on a partial-update boundary. The partial-update path
    /// aligns compressed transfers to four words even when returning to
    /// the full frame. The initial mode uses paired units throughout.
    /// linux: decon_reg_set_data_path_size, decon_reg_config_data_path_size.
    pub fn resize(engine: Engine, timing: &Timing, region: Rect) -> Result<Self> {
        Self::plan(engine, timing, region, true)
    }
    fn plan(engine: Engine, timing: &Timing, region: Rect, resize: bool) -> Result<Self> {
        timing.validate(engine)?;
        let partial = region != timing.bounds();
        if region.intersect(&timing.bounds()) != Some(region)
            || partial
                && (timing.trigger == Trigger::Video
                    || !timing.output.dsi()
                    || timing.output.dual())
        {
            return Err(Error::Invalid(Invalid::Region));
        }
        let height = region.height();
        let size = (height << 16) | region.width();
        let width = if timing.output.dual() {
            region.width() / 2
        } else {
            region.width()
        };
        let mut fifo = Self {
            size,
            primary: (height << 16) | width,
            secondary: if timing.output.dual() { width } else { 0 },
            slice: 0,
            control: [0; 2],
            groups: 0,
        };
        if let Some(cfg) = timing.compression {
            let geometry = cfg.geometry;
            let sw = u32::from(geometry.slice_width);
            let sh = u32::from(geometry.slice_height);
            let columns = u32::from(geometry.width) / sw;
            let per = columns / u32::from(timing.encoders);
            let first = region.x1.cast_unsigned() / sw;
            let end = region.x2.cast_unsigned() / sw;
            if !region.x1.cast_unsigned().is_multiple_of(sw)
                || !region.x2.cast_unsigned().is_multiple_of(sw)
                || !region.y1.cast_unsigned().is_multiple_of(sh)
                || !height.is_multiple_of(sh)
            {
                return Err(Error::Invalid(Invalid::Region));
            }
            let units = compressed_width(geometry.slice_width);
            fifo.groups = (((sw - 1) % 3 + 1) << 12) | sw.div_ceil(3);
            let align = partial || resize;
            fifo.slice = (sh << 16)
                | if align {
                    units.next_multiple_of(4)
                } else {
                    units
                };
            for i in 0..u32::from(timing.encoders) {
                let count = end.min((i + 1) * per).saturating_sub(first.max(i * per));
                let dual = per == 2 && count != 1;
                let change = columns > 1 && !dual;
                fifo.control[i as usize] = 0x220 | (u32::from(change) << 1) | u32::from(dual);
                let units_per_fifo = units << u32::from(dual);
                let units_per_fifo = if align {
                    units_per_fifo.next_multiple_of(4)
                } else {
                    units_per_fifo
                };
                if i == 0 {
                    fifo.primary = height << 16 | units_per_fifo;
                } else {
                    fifo.secondary = units_per_fifo;
                }
            }
        }
        Ok(fifo)
    }
    pub(crate) fn program(
        &self,
        m: &impl Mmio,
        sub: &impl Mmio,
        engine: Engine,
        t: Timing,
        pps: Option<&[u8; 128]>,
    ) {
        m.write(BLD_BG_IMG_SIZE_PRI, self.size);
        m.write(OF_SIZE_0, self.primary);
        m.write(OF_TH_TYPE, 5);
        if self.secondary != 0 {
            m.write(OF_SIZE_1, self.secondary);
        }
        if t.output.dual() {
            m.write(OF_SPLIT_SIZE, self.size);
            m.write(OF_SPLIT_IDX, u32::from(t.width) / 2);
        }
        if let Some(pps) = pps {
            m.write(OF_SIZE_2, self.slice);
            for i in 0..usize::from(t.encoders) {
                let id = engine as usize + i;
                sub.write(DSC_CONTROL1.at(id, 0x1000), self.control[i]);
                sub.write(DSC_CONTROL3.at(id, 0x1000), self.groups);
                let base = DSC_PPS00_03.at(id, 0x1000);
                for (j, word) in pps[..88].as_chunks::<4>().0.iter().enumerate() {
                    let mut value = u32::from_be_bytes([word[0], word[1], word[2], word[3]]);
                    // Register zero reserves the identifier and padding.
                    if j == 0 {
                        value &= 0xff00_00ff;
                    }
                    if j == 1 {
                        value = (value & 0xffff_0000) | (self.size >> 16);
                    }
                    sub.write(base.at(j, 4), value);
                }
            }
        }
    }
}
