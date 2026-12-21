//! Layer mixer and control-path stage routing.
//! linux: sde_crtc.c and sde_hw_{ctl,lm}.c.
use crate::{
    Error, Invalid, Result,
    pipe::{self, Pipe, Plane, origin, size},
    regs::{
        CTL_FETCH_PIPE_ACTIVE, CTL_LAYER, CTL_LAYER_EXT, CTL_LAYER_EXT2, CTL_LAYER_EXT3,
        LM_BLEND0_CONST_ALPHA, LM_BLEND0_OP, LM_BORDER_COLOR_0, LM_BORDER_COLOR_1,
        LM_FG_COLOR_FILL_COLOR_0, LM_FG_COLOR_FILL_COLOR_1, LM_FG_COLOR_FILL_SIZE,
        LM_FG_COLOR_FILL_XY, LM_OP_MODE, LM_OUT_SIZE,
    },
};
use dsi::handoff::Setup;
use hw::Mmio;
use scanout::{Alpha, Blend, Rect};
/// Solid fill in ten-bit G, B, R order with eight-bit alpha.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Color {
    /// Green.
    pub green: u16,
    /// Blue.
    pub blue: u16,
    /// Red.
    pub red: u16,
    /// Opacity.
    pub alpha: u8,
}

impl Color {
    /// Opaque black.
    pub const BLACK: Self = Self {
        green: 0,
        blue: 0,
        red: 0,
        alpha: 255,
    };
    fn valid(self) -> bool {
        (self.green | self.blue | self.red) < 1024
    }
    fn pack(self) -> (u32, u32) {
        (
            (u32::from(self.green) << 2) | (u32::from(self.blue) << 18),
            (u32::from(self.red) << 2) | (u32::from(self.alpha) << 20),
        )
    }
}
/// Constant-color dim layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fill {
    /// Mixer stage one through four.
    pub stage: u8,
    /// Fill bounds.
    pub rect: Rect,
    /// Fill components.
    pub color: Color,
    /// Fill outside the rectangle.
    pub exterior: bool,
}

/// Complete composition in arbitrary stage order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Up to two inputs on each pipe.
    pub planes: &'a [Plane<'a>],
    /// Solid color stages.
    pub fills: &'a [Fill],
    /// Background when the base stage is vacant.
    pub border: Color,
}

/// Combined alpha registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Factors {
    /// Blend selections and modifiers.
    pub op: u32,
    /// Foreground and background constants.
    pub alpha: u32,
}

impl Factors {
    /// Compute both factors in the same convention as sde_crtc.
    #[must_use]
    pub fn calculate(blend: Blend) -> Self {
        let a = u32::from(blend.opacity);
        let op = match (blend.alpha, a == 255) {
            (Alpha::Opaque, _) => 0x100,
            (Alpha::Premultiplied, true) => 0x600,
            (Alpha::Premultiplied, false) => 0x1a00,
            (Alpha::Coverage, true) => 0x602,
            (Alpha::Coverage, false) => 0x1a0a,
        };
        let b = if blend.alpha != Alpha::Opaque && a != 255 {
            a
        } else {
            255 - a
        };
        Self {
            op,
            alpha: a << 16 | b,
        }
    }
}
/// Highest blend stage in addition to the base layer.
pub const MAX_STAGE: u8 = 4;

fn reserve(mask: &mut u8, stage: u8) -> Result<()> {
    if stage > MAX_STAGE || *mask & (1 << stage) != 0 {
        return Err(Error::Invalid(Invalid::Blend));
    }
    *mask |= 1 << stage;
    Ok(())
}
impl Frame<'_> {
    /// Blank the mixer while leaving the timing engine active.
    pub const BLACK: Self = Self {
        planes: &[],
        fills: &[],
        border: Color::BLACK,
    };
    /// Check the whole scene before the controller updates any shadow state.
    pub fn validate(&self, bounds: Rect) -> Result<()> {
        if !self.border.valid() || self.planes.len() + self.fills.len() > usize::from(MAX_STAGE) + 1
        {
            return Err(Error::Invalid(Invalid::Blend));
        }
        let mut used = 0;
        let mut first = [None; 2];
        let mut pair = [false; 2];
        for &p in self.planes {
            reserve(&mut used, p.stage)?;
            if p.stage == 0 && p.blend != Blend::OPAQUE
                || p.blend.alpha != Alpha::Opaque && !p.layer.image.format.alpha()
            {
                return Err(Error::Invalid(Invalid::Blend));
            }
            p.check(bounds)?;
            let i = p.pipe as usize;
            if let Some(other) = first[i] {
                if pair[i] {
                    return Err(Error::Invalid(Invalid::Multirect));
                }
                pipe::multirect(other, p)?;
                pair[i] = true;
            } else {
                first[i] = Some(p);
            }
        }
        for f in self.fills {
            reserve(&mut used, f.stage)?;
            if f.stage == 0 || !f.color.valid() || f.rect.intersect(&bounds) != Some(f.rect) {
                return Err(Error::Invalid(Invalid::Blend));
            }
        }
        Ok(())
    }
    pub(crate) fn program(
        &self,
        m: &Setup<impl Mmio>,
        bounds: Rect,
        bank: u8,
        high: bool,
    ) -> Result<u32> {
        let mut flush = (1 << 17) | (1 << 6);
        let mut active = 0;
        let mut route = 0;
        let mut ext2 = 0;
        let mut ext3 = 0;
        for pipe in [Pipe::Vig, Pipe::Dma] {
            let mut planes = self.planes.iter().copied().filter(|p| p.pipe == pipe);
            if let Some(first) = planes.next() {
                let second = planes.next();
                pipe::program(m, first, second, bank, high)?;
                let one = u32::from(first.stage) + 1;
                let two = second.map_or(0, |p| u32::from(p.stage) + 1);
                match pipe {
                    Pipe::Vig => {
                        active |= 1 << 16;
                        flush |= 1;
                        route |= one;
                        ext3 = two;
                    }
                    Pipe::Dma => {
                        active |= 1;
                        flush |= 1 << 11;
                        route |= one << 18;
                        ext2 = two << 8;
                    }
                }
            }
        }
        if !self.planes.iter().any(|p| p.stage == 0) {
            route |= 1 << 24;
        }
        let (gb, ra) = self.border.pack();
        m.write(LM_OUT_SIZE, size(bounds))?;
        m.write(LM_BORDER_COLOR_0, gb)?;
        m.write(LM_BORDER_COLOR_1, ra)?;
        let mut op = 0;
        let mut base_alpha = false;
        for stage in 0u8..=MAX_STAGE {
            let i = usize::from(stage.saturating_sub(1));
            if let Some(p) = self.planes.iter().find(|p| p.stage == stage) {
                let alpha = p.layer.image.format.alpha();
                if stage == 0 {
                    base_alpha = alpha;
                } else {
                    let f = Factors::calculate(p.blend);
                    m.write(LM_BLEND0_CONST_ALPHA.at(i, 0x18), f.alpha)?;
                    m.write(LM_BLEND0_OP.at(i, 0x18), f.op)?;
                }
                if base_alpha && !alpha {
                    op = 0;
                } else {
                    op |= 1 << stage;
                }
            } else if stage != 0 {
                if let Some(f) = self.fills.iter().find(|p| p.stage == stage) {
                    let (gb, ra) = f.color.pack();
                    let a = u32::from(f.color.alpha);
                    m.write(LM_FG_COLOR_FILL_COLOR_0.at(i, 0x18), gb)?;
                    m.write(LM_FG_COLOR_FILL_COLOR_1.at(i, 0x18), ra)?;
                    m.write(LM_FG_COLOR_FILL_SIZE.at(i, 0x18), size(f.rect))?;
                    m.write(LM_FG_COLOR_FILL_XY.at(i, 0x18), origin(f.rect))?;
                    m.write(LM_BLEND0_CONST_ALPHA.at(i, 0x18), (a << 16) | (255 - a))?;
                    m.write(
                        LM_BLEND0_OP.at(i, 0x18),
                        0x10100 | (u32::from(f.exterior) << 17),
                    )?;
                    op |= 1 << stage;
                } else {
                    m.write(LM_BLEND0_OP.at(i, 0x18), 0)?;
                }
            }
        }
        m.write(LM_OP_MODE, op)?;
        m.write(CTL_LAYER, route)?;
        m.write(CTL_LAYER_EXT, 0)?;
        m.write(CTL_LAYER_EXT2, ext2)?;
        m.write(CTL_LAYER_EXT3, ext3)?;
        m.write(CTL_FETCH_PIPE_ACTIVE, active)?;
        Ok(flush)
    }
}
