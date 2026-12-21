//! INTF timing generator and command-mode tear checker.
//! linux: sde_encoder_phys_{vid,cmd}.c and sde_hw_intf.c.
use crate::{
    Error, Invalid, Result,
    regs::{
        INTF_ACTIVE_DATA_HCTL, INTF_ACTIVE_HCTL, INTF_ACTIVE_V_END_F0, INTF_ACTIVE_V_START_F0,
        INTF_BORDER_COLOR, INTF_CONFIG, INTF_CONFIG2, INTF_DISPLAY_DATA_HCTL, INTF_DISPLAY_HCTL,
        INTF_DISPLAY_V_END_F0, INTF_DISPLAY_V_START_F0, INTF_FRAME_LINE_COUNT_EN, INTF_HSYNC_CTL,
        INTF_HSYNC_SKEW, INTF_MUX, INTF_PANEL_FORMAT, INTF_POLARITY_CTL, INTF_PROG_FETCH_START,
        INTF_TEAR_AUTOREFRESH_CONFIG, INTF_TEAR_MDP_VSYNC_SEL, INTF_TEAR_RD_PTR_IRQ,
        INTF_TEAR_START_POS, INTF_TEAR_SYNC_CONFIG_HEIGHT, INTF_TEAR_SYNC_CONFIG_VSYNC,
        INTF_TEAR_SYNC_THRESH, INTF_TEAR_SYNC_WRCOUNT, INTF_TEAR_TEAR_CHECK_EN,
        INTF_TEAR_VSYNC_INIT_VAL, INTF_TEAR_WR_PTR_IRQ, INTF_UNDERFLOW_COLOR, INTF_VSYNC_PERIOD_F0,
        INTF_VSYNC_PULSE_WIDTH_F0, PP_DITHER, PP_DITHER_DEPTH, PP_DITHER_MATRIX,
    },
};
use dsi::{Format, Link, Traffic, handoff::Setup};
use hw::{Barrier, Fence, Mmio};
use scanout::Rect;

/// Command-mode line synchronization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tear {
    /// VSYNC reference clock.
    pub clock_hz: u32,
    /// VSYNC source selector.
    pub source: u8,
    /// Synchronize to the external tear signal.
    pub external: bool,
    /// Start threshold in lines.
    pub start: u16,
    /// Continue threshold in lines.
    pub resume: u16,
}

impl Tear {
    /// Four-line default thresholds from sde_encoder_phys_cmd.
    #[must_use]
    pub const fn new(clock_hz: u32, source: u8) -> Self {
        Self {
            clock_hz,
            source,
            external: true,
            start: 4,
            resume: 4,
        }
    }
    fn divisor(self, vdisplay: u32, vtotal: u32, fps: u32) -> Result<u32> {
        let rate = u64::from(vtotal) * u64::from(fps);
        let div = u64::from(self.clock_hz).checked_div(rate).unwrap_or(0);
        if self.source > 15
            || div == 0
            || div >= 1 << 19
            || vdisplay + u32::from(self.start) + 1 >= 0xfff0
        {
            return Err(Error::Invalid(Invalid::Tear));
        }
        Ok(div as u32)
    }
}
/// Single-mixer DSI timing in interface clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Visible source dimensions.
    pub bounds: Rect,
    /// Nominal refresh rate.
    pub refresh: u32,
    /// Period and sync pulse.
    pub horizontal: u32,
    /// Pixel clocks per frame.
    pub period: u32,
    /// Vertical sync pulse in pixel clocks.
    pub pulse: u32,
    /// First and last visible columns.
    pub window: u32,
    /// First visible row start.
    pub start: u32,
    /// Last visible row end.
    pub end: u32,
    /// Prefetch trigger or zero.
    pub fetch: u32,
    /// Tear counter divisor or zero.
    pub divisor: u32,
}

impl Timing {
    /// DSI compression shortens only the active horizontal region.
    pub fn calculate(link: &Link, tear: Option<Tear>) -> Result<Self> {
        let width = u32::from(
            link.active_clocks()
                .map_err(|_| Error::Invalid(Invalid::Timing))?,
        );
        let mode = link.mode;
        let refresh = mode.vrefresh();
        let visible = u32::from(mode.hdisplay);
        let height = u32::from(mode.vdisplay);
        let htotal = u32::from(mode.htotal) - visible + width;
        let vtotal = u32::from(mode.vtotal);
        let column = u32::from(mode.htotal - mode.hsync_start);
        let row = u32::from(mode.vtotal - mode.vsync_start);
        let vfp = u32::from(mode.vsync_start - mode.vdisplay);
        let hp = u32::from(mode.hsync_end - mode.hsync_start);
        let vp = u32::from(mode.vsync_end - mode.vsync_start);
        let cmd = link.traffic == Traffic::Command;
        if visible > 2048 || height > 0x3fff || refresh == 0 || !cmd && (hp == 0 || vp == 0) {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let divisor = match (tear, cmd) {
            (None, false) => 0,
            (Some(t), true) => t.divisor(height, vtotal, refresh)?,
            _ => return Err(Error::Invalid(Invalid::Tear)),
        };
        // This revision delays programmed fetch by one scanline.
        let budget = (u64::from(refresh.max(60)) * 24 / 60) as u32;
        let lines = if row >= budget { 2 } else { budget - row }.min(vfp);
        let fetch = if lines < 2 || cmd {
            0
        } else {
            (vtotal - lines + 1) * htotal + 1
        };
        Ok(Self {
            bounds: Rect::from_size(visible, height),
            refresh,
            horizontal: (htotal << 16) | hp,
            period: htotal * vtotal,
            pulse: htotal * vp,
            window: ((column + width - 1) << 16) | column,
            start: row * htotal,
            end: (row + height) * htotal - 1,
            fetch,
            divisor,
        })
    }

    pub(crate) fn program(
        self,
        m: &Setup<impl Mmio>,
        h: &impl Barrier,
        link: &Link,
        tear: Option<Tear>,
    ) -> Result<()> {
        m.write(INTF_MUX, 0)?;
        m.write(INTF_TEAR_TEAR_CHECK_EN, 0)?;
        m.write(INTF_TEAR_AUTOREFRESH_CONFIG, 0)?;
        m.write(
            INTF_CONFIG2,
            if link.compression.is_some() {
                0
            } else {
                1 << 4
            },
        )?;
        if let Some(t) = tear {
            let v = self.bounds.height();
            let sync = self.divisor | (u32::from(t.external) << 20);
            m.write(INTF_TEAR_MDP_VSYNC_SEL, u32::from(t.source))?;
            m.write(INTF_TEAR_SYNC_CONFIG_VSYNC, sync)?;
            h.fence(Fence::Full);
            m.write(INTF_TEAR_SYNC_CONFIG_HEIGHT, 0xfff0)?;
            m.write(INTF_TEAR_VSYNC_INIT_VAL, v)?;
            m.write(INTF_TEAR_RD_PTR_IRQ, v + 1)?;
            m.write(INTF_TEAR_WR_PTR_IRQ, 1)?;
            m.write(INTF_TEAR_START_POS, v)?;
            m.write(
                INTF_TEAR_SYNC_THRESH,
                u32::from(t.resume) << 16 | u32::from(t.start),
            )?;
            m.write(INTF_TEAR_SYNC_CONFIG_VSYNC, sync | (1 << 19))?;
            h.fence(Fence::Full);
            m.write(INTF_TEAR_SYNC_WRCOUNT, v + u32::from(t.start) + 1)?;
            m.write(INTF_TEAR_TEAR_CHECK_EN, 1)?;
        } else {
            m.write(INTF_HSYNC_CTL, self.horizontal)?;
            m.write(INTF_VSYNC_PERIOD_F0, self.period)?;
            m.write(INTF_VSYNC_PULSE_WIDTH_F0, self.pulse)?;
            m.write(INTF_DISPLAY_HCTL, self.window)?;
            m.write(INTF_ACTIVE_HCTL, self.window)?;
            m.write(INTF_DISPLAY_V_START_F0, self.start)?;
            m.write(INTF_DISPLAY_V_END_F0, self.end)?;
            m.write(INTF_ACTIVE_V_START_F0, self.start)?;
            m.write(INTF_ACTIVE_V_END_F0, self.end)?;
            m.write(INTF_UNDERFLOW_COLOR, 255)?;
            m.write(INTF_BORDER_COLOR, 0)?;
            m.write(INTF_HSYNC_SKEW, 0)?;
            m.write(INTF_POLARITY_CTL, 0)?;
            m.write(INTF_FRAME_LINE_COUNT_EN, 3)?;
            m.write(INTF_PROG_FETCH_START, self.fetch)?;
            m.write(INTF_CONFIG, (3 << 29) | (u32::from(self.fetch != 0) << 31))?;
            m.write(
                INTF_PANEL_FORMAT,
                0x2100
                    | match link.format {
                        Format::Rgb565 => 0x16,
                        Format::Rgb666 | Format::Loose666 => 0x2a,
                        Format::Rgb888 => 0x3f,
                    },
            )?;
            m.write(INTF_DISPLAY_DATA_HCTL, self.window)?;
            m.write(INTF_ACTIVE_DATA_HCTL, 0)?;
        }
        Ok(())
    }
}

/// Four by four ordered dithering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dither {
    /// Threshold values zero through fifteen.
    pub matrix: [u8; 16],
    /// Cycle the matrix on successive frames.
    pub temporal: bool,
}

impl Dither {
    /// Bayer matrix.
    pub const BAYER: Self = Self {
        matrix: [0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5],
        temporal: false,
    };
    pub(crate) fn program(self, m: &Setup<impl Mmio>, format: Format) -> Result<()> {
        let depths = match format {
            Format::Rgb565 => 0x16,
            Format::Rgb666 | Format::Loose666 => 0x2a,
            Format::Rgb888 => 0x3f,
        };
        m.write(PP_DITHER_DEPTH, depths | (u32::from(self.temporal) << 8))?;
        for (i, value) in matrix(&self.matrix) {
            m.set(PP_DITHER_MATRIX.at(i, 4), 0xffff, value)?;
        }
        m.set(PP_DITHER, 1, 1)?;
        Ok(())
    }
}

/// Both PP dither and PA dither store rows of four 4-bit thresholds.
pub(crate) fn matrix(values: &[u8; 16]) -> impl Iterator<Item = (usize, u32)> {
    values
        .as_chunks::<4>()
        .0
        .iter()
        .enumerate()
        .map(|(i, row)| (i, row.iter().rev().fold(0, |v, &n| (v << 4) | u32::from(n))))
}
