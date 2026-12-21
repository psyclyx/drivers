//! Panel timings and lane budgets shared by host implementations.
use crate::{Channel, Error, Mode, dcs, ty};
use fb::Rect;

/// Uncompressed DSI pixel packing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Packed RGB 5:6:5.
    Rgb565,
    /// Packed RGB 6:6:6.
    Rgb666,
    /// Three-byte RGB 6:6:6.
    Loose666,
    /// Packed RGB 8:8:8.
    Rgb888,
}

impl Format {
    /// Serialized bits per pixel. linux: mipi_dsi_pixel_format_to_bpp.
    pub const fn bpp(self) -> u8 {
        match self {
            Self::Rgb565 => 16,
            Self::Rgb666 => 18,
            Self::Loose666 | Self::Rgb888 => 24,
        }
    }
    /// Pixel stream data type.
    pub const fn kind(self) -> u8 {
        match self {
            Self::Rgb565 => ty::RGB565,
            Self::Rgb666 => ty::RGB666,
            Self::Loose666 => ty::RGB666_LOOSE,
            Self::Rgb888 => ty::RGB888,
        }
    }
}
/// Transfer mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Traffic {
    /// Command mode with memory write packets.
    Command,
    /// Non-burst video with sync events.
    SyncEvent,
    /// Non-burst video with sync pulses.
    SyncPulse,
    /// Burst mode video.
    Burst,
}

/// Validated DCS column and page addresses. The stored bounds are
/// inclusive on the wire. Use [Link::window] for active image updates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    x: [u16; 2],
    y: [u16; 2],
}
impl Window {
    /// Encode a nonempty, half-open framebuffer rectangle. This also
    /// permits panels with a native RAM window larger than the scan area.
    pub fn new(r: Rect) -> Result<Self, Error> {
        if !r.is_visible() || r.x1 < 0 || r.y1 < 0 || r.x2 > 65536 || r.y2 > 65536 {
            return Err(Error::Timing);
        }
        Ok(Self {
            x: [
                r.x1.cast_unsigned() as u16,
                (r.x2 - 1).cast_unsigned() as u16,
            ],
            y: [
                r.y1.cast_unsigned() as u16,
                (r.y2 - 1).cast_unsigned() as u16,
            ],
        })
    }
    const fn command(cmd: u8, [first, last]: [u16; 2]) -> [u8; 5] {
        let [a, b] = first.to_be_bytes();
        let [c, d] = last.to_be_bytes();
        [cmd, a, b, c, d]
    }
    /// SET_COLUMN_ADDRESS. linux: mipi_dsi_dcs_set_column_address.
    pub const fn columns(self) -> [u8; 5] {
        Self::command(dcs::COLUMN, self.x)
    }
    /// SET_PAGE_ADDRESS. linux: mipi_dsi_dcs_set_page_address.
    pub const fn pages(self) -> [u8; 5] {
        Self::command(dcs::PAGE, self.y)
    }
}

/// One display link, before controller-specific tuning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// Frame timing.
    pub mode: Mode,
    /// Virtual channel.
    pub channel: Channel,
    /// Active D-PHY data lanes.
    pub lanes: u8,
    /// Source pixel format.
    pub format: Format,
    /// Command or video mode.
    pub traffic: Traffic,
    /// Continuous high-speed clock.
    pub continuous: bool,
    /// Transmit end-of-transmission packets.
    pub eot: bool,
    /// Optional RGB888 DSC parameter set.
    pub compression: Option<dsc::Config>,
}

impl Link {
    /// Validate non-interlaced timing and matching compression geometry.
    pub fn validate(&self) -> Result<(), Error> {
        if !(1..=4).contains(&self.lanes) {
            return Err(Error::Lanes);
        }
        let m = self.mode;
        if m.interlace
            || m.clock_khz == 0
            || m.hdisplay == 0
            || m.vdisplay == 0
            || m.hdisplay > m.hsync_start
            || m.hsync_start > m.hsync_end
            || m.hsync_end > m.htotal
            || m.vdisplay > m.vsync_start
            || m.vsync_start > m.vsync_end
            || m.vsync_end > m.vtotal
            || self.format == Format::Rgb666 && !m.hdisplay.is_multiple_of(4)
        {
            return Err(Error::Timing);
        }
        if let Some(c) = self.compression {
            let g = c.geometry;
            if self.format != Format::Rgb888
                || g.width != m.hdisplay
                || g.height != m.vdisplay
                || dsc::Rate::compute(g).is_err()
            {
                return Err(Error::Compression);
            }
        }
        Ok(())
    }
    /// Validate an active command-mode region against the image dimensions
    /// and the packing or compression grid. The caller must also configure
    /// the host and scanout engine for the same region.
    pub fn window(&self, region: Rect) -> Result<Window, Error> {
        self.validate()?;
        let window = Window::new(region)?;
        if self.traffic != Traffic::Command
            || region.x2 > i32::from(self.mode.hdisplay)
            || region.y2 > i32::from(self.mode.vdisplay)
            || self.format == Format::Rgb666 && !region.width().is_multiple_of(4)
        {
            return Err(Error::Timing);
        }
        if let Some(c) = self.compression {
            let g = c.geometry;
            if !(region.x1.cast_unsigned() as u16).is_multiple_of(g.slice_width)
                || !(region.y1.cast_unsigned() as u16).is_multiple_of(g.slice_height)
                || !(region.x2.cast_unsigned() as u16).is_multiple_of(g.slice_width)
                || !(region.y2.cast_unsigned() as u16).is_multiple_of(g.slice_height)
            {
                return Err(Error::Compression);
            }
        }
        Ok(window)
    }
    /// Active interface clocks on an RGB pixel bus. When carrying
    /// eight-bit DSC over RGB888, each clock transports three bytes.
    /// Blanking intervals retain their original lengths.
    pub fn active_clocks(&self) -> Result<u16, Error> {
        self.validate()?;
        let w = self.mode.hdisplay;
        Ok(if self.compression.is_some() {
            w.div_ceil(3)
        } else {
            w
        })
    }

    /// Change the video refresh rate by stretching or shrinking only
    /// the vertical front porch. Start from the base link for each mode
    /// to avoid accumulation of integer line rounding.
    ///
    /// Keeps the logical pixel clock, horizontal timing, back porch and
    /// sync widths. The resulting mode must round to the requested Hz.
    /// linux: dsi_display_dfps_calc_front_porch.
    pub fn with_vfp_refresh(&self, hz: u32) -> Result<Self, Error> {
        self.validate()?;
        if self.traffic == Traffic::Command || hz == 0 {
            return Err(Error::Timing);
        }
        let old = self.mode.vrefresh();
        let total = adjusted_total(self.mode.vtotal, old, hz).ok_or(Error::Timing)?;
        let m = self.mode;
        let mut next = *self;
        next.mode.vtotal = total;
        next.mode.vsync_start = total
            .checked_sub(m.vtotal - m.vsync_start)
            .ok_or(Error::Timing)?;
        next.mode.vsync_end = total
            .checked_sub(m.vtotal - m.vsync_end)
            .ok_or(Error::Timing)?;
        next.validate()?;
        if next.mode.vrefresh() != hz {
            return Err(Error::Timing);
        }
        Ok(next)
    }

    /// Active row bytes on the wire for a validated link.
    pub fn row_bytes(&self) -> Result<u32, Error> {
        self.validate()?;
        let bpp = if self.compression.is_some() {
            8
        } else {
            self.format.bpp()
        };
        Ok((u32::from(self.mode.hdisplay) * u32::from(bpp)).div_ceil(8))
    }
    /// Bit rate per lane if blanking takes the pixel clock budget.
    /// Command-mode hosts and burst links may have different blanking.
    /// Factor packet overhead and clock margins into the host settings.
    pub fn lane_rate(&self) -> Result<u64, Error> {
        self.validate()?;
        let bpp = if self.compression.is_some() {
            8
        } else {
            self.format.bpp()
        };
        Ok(
            (u64::from(self.mode.clock_khz) * 1000 * u64::from(bpp))
                .div_ceil(u64::from(self.lanes)),
        )
    }
    /// Active pixel payload only. Excludes blanking and packet overhead.
    pub fn active_rate(&self) -> Result<u64, Error> {
        let row = u128::from(self.row_bytes()?);
        let m = self.mode;
        let per_second = row * 8 * u128::from(m.vdisplay) * u128::from(m.clock_khz) * 1000;
        let total = u128::from(m.htotal) * u128::from(m.vtotal) * u128::from(self.lanes);
        Ok(per_second.div_ceil(total) as u64)
    }
}
/// Change a frame by a whole number of lines. Rounding the difference
/// toward zero also matches the kernel when the new total is shorter.
pub(crate) fn adjusted_total(total: u16, old: u32, hz: u32) -> Option<u16> {
    if old == 0 || hz == 0 {
        return None;
    }
    let lines = u64::from(total);
    let diff = lines * u64::from(hz.abs_diff(old)) / u64::from(hz);
    u16::try_from(if hz < old { lines + diff } else { lines - diff }).ok()
}

/// Lane-to-pad permutation. Hardware with one of a few fixed lane maps
/// may further constrain this value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lanes([u8; 4]);
impl Lanes {
    /// Natural order.
    pub const STRAIGHT: Self = Self([0, 1, 2, 3]);
    /// Validate a one-to-one mapping.
    pub fn new(pads: [u8; 4]) -> Result<Self, Error> {
        let mut seen = 0;
        for pad in pads {
            if pad > 3 || seen & (1 << pad) != 0 {
                return Err(Error::Lanes);
            }
            seen |= 1 << pad;
        }
        Ok(Self(pads))
    }
    /// Physical pads in logical lane order.
    pub const fn pads(self) -> [u8; 4] {
        self.0
    }
    /// Active data pads.
    pub fn mask(self, count: u8) -> Result<u8, Error> {
        if !(1..=4).contains(&count) {
            return Err(Error::Lanes);
        }
        Ok(self.0[..usize::from(count)]
            .iter()
            .fold(0, |bits, &pad| bits | 1 << pad))
    }
}
