//! Window ownership, placement and Porter-Duff blending.
//! linux: decon_reg_set_win_bnd_function and decon_reg_set_window_control.
use crate::{
    Error, Invalid, Result,
    regs::{
        CON_WIN, WIN_COLORMAP_0, WIN_COLORMAP_1, WIN_EN_F, WIN_END_POSITION, WIN_FUNC_CON_0,
        WIN_FUNC_CON_1, WIN_MAPCOLOR_EN_F, WIN_START_POSITION, WIN_START_TIME_CON,
    },
};
use hw::Mmio;
use scanout::{Alpha, Blend, Rect};
/// One mixer input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// DPP channel ID in logical order.
    Channel(u8),
    /// Constant ARGB8888 color.
    Color(u32),
}

/// A window in update-local coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Mixer slot, increasing from back to front.
    pub index: u8,
    /// Pixel producer.
    pub source: Source,
    /// Position and dimensions.
    pub dst: Rect,
    /// Pixel and plane alpha.
    pub blend: Blend,
    /// Earliest line for this window.
    pub start_line: u16,
}

impl Window {
    /// Opaque window with no additional line delay.
    #[must_use]
    pub const fn new(index: u8, source: Source, dst: Rect) -> Self {
        Self {
            index,
            source,
            dst,
            blend: Blend::OPAQUE,
            start_line: 0,
        }
    }
}

/// Logical DPP 7 follows a hole in the hardware channel map.
#[must_use]
pub const fn mux(channel: u8) -> Option<u32> {
    match channel {
        0..=6 => Some(channel as u32),
        7..=13 => Some(channel as u32 + 1),
        _ => None,
    }
}
/// Plane opacity and user-defined foreground/background factors.
#[must_use]
pub const fn blend_words(blend: Blend) -> (u32, u32) {
    let factors = match blend.alpha {
        Alpha::Opaque => 0x0600_0600,
        Alpha::Coverage => 0x0a0b_0a0b,
        Alpha::Premultiplied => 0x060b_060b,
    };
    ((blend.opacity as u32) << 16 | 0xd02, factors)
}
/// Expand color components by bit replication when the mixer is ten-bit.
#[must_use]
pub const fn color_words(argb: u32, ten_bit: bool) -> (u32, u32) {
    const fn component(v: u32, ten: bool) -> u32 {
        let n = v & 255;
        if ten { (n << 2) | (n >> 6) } else { n }
    }
    let a = argb >> 24;
    let r = component(argb >> 16, ten_bit);
    let g = component(argb >> 8, ten_bit);
    let b = component(argb, ten_bit);
    ((a << 16) | r, (g << 16) | b)
}
/// Check the entire transaction before writing a single window.
/// Returns the enabled window mask.
pub fn validate(windows: &[Window], owned: u16, bounds: Rect) -> Result<u16> {
    let mut used = 0;
    let mut channels = 0u16;
    for w in windows {
        if w.index >= 14
            || owned & (1 << w.index) == 0
            || used & (1 << w.index) != 0
            || w.start_line >= 0x4000
            || w.dst.x1 < 0
            || w.dst.y1 < 0
            || w.dst.x2 > 0x4000
            || w.dst.y2 > 0x4000
            || w.dst.intersect(&bounds) != Some(w.dst)
        {
            return Err(Error::Invalid(Invalid::Window));
        }
        if let Source::Channel(ch) = w.source {
            if mux(ch).is_none() || channels & (1 << ch) != 0 {
                return Err(Error::Invalid(Invalid::Channel));
            }
            channels |= 1 << ch;
        }
        used |= 1 << w.index;
    }
    Ok(used)
}
pub(crate) fn program(
    win: &impl Mmio,
    con: &impl Mmio,
    windows: &[Window],
    disable: u16,
    ten_bit: bool,
) {
    let mut clear = disable;
    while clear != 0 {
        let index = clear.trailing_zeros() as usize;
        con.write(CON_WIN.at(index, 0x1000), 0);
        clear &= clear - 1;
    }
    for w in windows {
        let i = usize::from(w.index);
        let (func, coeff) = blend_words(w.blend);
        win.write(WIN_FUNC_CON_0.at(i, 0x1000), func);
        win.write(WIN_FUNC_CON_1.at(i, 0x1000), coeff);
        let start = (w.dst.y1.cast_unsigned() << 16) | w.dst.x1.cast_unsigned();
        let end = ((w.dst.y2.cast_unsigned() - 1) << 16) | (w.dst.x2.cast_unsigned() - 1);
        win.write(WIN_START_POSITION.at(i, 0x1000), start);
        win.write(WIN_END_POSITION.at(i, 0x1000), end);
        win.write(WIN_START_TIME_CON.at(i, 0x1000), u32::from(w.start_line));
        let ctrl = match w.source {
            Source::Channel(ch) => mux(ch).unwrap_or(0) << 4,
            Source::Color(color) => {
                let (ar, gb) = color_words(color, ten_bit);
                win.write(WIN_COLORMAP_0.at(i, 0x1000), ar);
                win.write(WIN_COLORMAP_1.at(i, 0x1000), gb);
                WIN_MAPCOLOR_EN_F
            }
        };
        con.write(CON_WIN.at(i, 0x1000), ctrl | WIN_EN_F);
    }
}
