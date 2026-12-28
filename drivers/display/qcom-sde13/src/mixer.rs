//! A pair of mixers, each composing half of the display.
//! linux: sde_crtc.c _sde_crtc_blend_setup_mixer and sde_hw_lm.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    path::Path,
    pipe::{Pipes, Plane, origin, size},
    regs::{
        CTL_FETCH_PIPE_ACTIVE, CTL_LAYER_ACTIVE, CTL_PIPE_ACTIVE, LM_BG_SRC_SEL,
        LM_BLEND0_CONST_ALPHA, LM_BLEND0_FG_SRC_SEL, LM_BLEND0_OP, LM_BORDER_COLOR_0,
        LM_BORDER_COLOR_1, LM_FG_COLOR_FILL_COLOR_0, LM_FG_COLOR_FILL_COLOR_1,
        LM_FG_COLOR_FILL_SIZE, LM_FG_COLOR_FILL_XY, LM_OP_MODE, LM_OUT_SIZE,
        LM1_BLEND0_CONST_ALPHA, LM1_BLEND0_FG_SRC_SEL, LM1_BLEND0_OP, LM1_FG_COLOR_FILL_COLOR_0,
        LM1_FG_COLOR_FILL_COLOR_1, LM1_FG_COLOR_FILL_SIZE, LM1_FG_COLOR_FILL_XY, MIXER, STAGE,
    },
};
use hw::{Mmio, Reg};
use scanout::{Alpha, Blend, Rect};

/// Highest blend stage. linux: qcom,sde-mixer-blendstages of eleven.
pub const MAX_STAGE: u8 = 10;
/// A stage without a source.
pub(crate) const VACANT: u32 = 0xc0c0;
/// Blend the alpha component of a used stage too.
/// linux: sde_hw_lm_setup_color3_v1.
const OUTPUT_ALPHA: u32 = 1 << 30;
const CONST_ALPHA: [Reg<u32>; 2] = [LM_BLEND0_CONST_ALPHA, LM1_BLEND0_CONST_ALPHA];
const OP: [Reg<u32>; 2] = [LM_BLEND0_OP, LM1_BLEND0_OP];
const SOURCE: [Reg<u32>; 2] = [LM_BLEND0_FG_SRC_SEL, LM1_BLEND0_FG_SRC_SEL];
const FILL: [[Reg<u32>; 4]; 2] = [
    [
        LM_FG_COLOR_FILL_COLOR_0,
        LM_FG_COLOR_FILL_COLOR_1,
        LM_FG_COLOR_FILL_SIZE,
        LM_FG_COLOR_FILL_XY,
    ],
    [
        LM1_FG_COLOR_FILL_COLOR_0,
        LM1_FG_COLOR_FILL_COLOR_1,
        LM1_FG_COLOR_FILL_SIZE,
        LM1_FG_COLOR_FILL_XY,
    ],
];
const BAD: Error = Error::Invalid(Invalid::Blend);

/// Widen an opacity so that 255 becomes 1023.
const fn wide(a: u8) -> u32 {
    let a = a as u32;
    a << 2 | a >> 6
}

/// Solid color with ten-bit components.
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
    const fn valid(self) -> bool {
        (self.green | self.blue | self.red) < 1024
    }
    fn pack(self) -> [u32; 2] {
        [
            u32::from(self.green) | (u32::from(self.blue) << 16),
            u32::from(self.red) | (wide(self.alpha) << 16),
        ]
    }
}

/// Constant-color layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fill {
    /// Mixer stage zero through ten.
    pub stage: u8,
    /// Bounds on screen.
    pub rect: Rect,
    /// Components.
    pub color: Color,
    /// Fill everything outside the rectangle instead.
    pub exterior: bool,
}
impl Fill {
    /// Part drawn by one mixer in its own coordinates.
    /// linux: _sde_crtc_setup_dim_layer_cfg.
    #[must_use]
    pub fn half(&self, half: Rect) -> Option<(Rect, bool)> {
        match self.rect.intersect(&half) {
            Some(r) => Some((r.translate(-half.x1, 0), self.exterior)),
            None if self.exterior => Some((half.translate(-half.x1, 0), false)),
            None => None,
        }
    }
}

/// Complete composition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    /// At most one layer on each pipe.
    pub planes: &'a [Plane<'a>],
    /// Solid stages.
    pub fills: &'a [Fill],
    /// Color below all stages.
    pub border: Color,
}

/// Blend registers of a stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Factors {
    /// Factor selections and modifiers.
    pub op: u32,
    /// Ten-bit foreground constant above the background one.
    pub alpha: u32,
}
impl Factors {
    /// linux: _sde_crtc_setup_blend_cfg and sde_hw_lm_setup_blend_config_combined_alpha.
    #[must_use]
    pub fn calculate(blend: Blend) -> Self {
        let a = wide(blend.opacity);
        let full = blend.opacity == 255;
        let op = match (blend.alpha, full) {
            (Alpha::Opaque, _) => 0x100,
            (Alpha::Premultiplied, true) => 0x600,
            (Alpha::Premultiplied, false) => 0x1a00,
            (Alpha::Coverage, true) => 0x602,
            (Alpha::Coverage, false) => 0x1a0a,
        };
        let b = if blend.alpha == Alpha::Opaque || full {
            0x3ff - a
        } else {
            a
        };
        Self {
            op,
            alpha: a << 16 | b,
        }
    }
}

fn reserve(mask: &mut u16, stage: u8) -> Result<()> {
    if stage > MAX_STAGE || *mask & (1 << stage) != 0 {
        return Err(BAD);
    }
    *mask |= 1 << stage;
    Ok(())
}
/// Left or right half of the display.
pub(crate) const fn half(bounds: Rect, i: usize) -> Rect {
    let w = bounds.width() / 2;
    Rect::new((i as u32 * w).cast_signed(), 0, w, bounds.height())
}

impl Frame<'_> {
    /// Black without any fetch.
    pub const BLACK: Self = Self {
        planes: &[],
        fills: &[],
        border: Color::BLACK,
    };
    /// Check the whole scene before any register changes.
    pub fn validate(&self, bounds: Rect, owned: Pipes) -> Result<()> {
        if !self.border.valid() {
            return Err(BAD);
        }
        let mut stages = 0;
        let mut pipes = Pipes::NONE;
        for p in self.planes {
            reserve(&mut stages, p.stage)?;
            if !owned.contains(p.pipe) || pipes.contains(p.pipe) {
                return Err(Error::Unsupported(Unsupported::Pipe));
            }
            pipes = pipes.with(p.pipe);
            p.check(bounds)?;
        }
        for f in self.fills {
            reserve(&mut stages, f.stage)?;
            if !f.color.valid() || f.rect.intersect(&bounds) != Some(f.rect) {
                return Err(BAD);
            }
        }
        Ok(())
    }
    /// Update bits of CTL and its two mixers. linux: mixer_tbl.
    pub(crate) const fn flush(index: usize) -> u32 {
        (1 << 17) | [3 << 6, 3 << 8, 1 << 10 | 1 << 20][index]
    }
    /// Write shadow registers and return the flush bits they need.
    pub(crate) fn program(&self, m: &impl Mmio, path: &Path) -> Result<u32> {
        let (count, bounds) = (path.mixers, path.bounds);
        let mut flush = Self::flush(path.index);
        let mut pipes = Pipes::NONE;
        for p in self.planes {
            p.program(m, path.usage)?;
            pipes = pipes.with(p.pipe);
            flush |= p.pipe.flush();
        }
        let ctl = path.ctl(m);
        let m = &path.pair(m);
        let [gb, ra] = self.border.pack();
        for i in 0..count {
            let part = if count == 2 { half(bounds, i) } else { bounds };
            m.write(LM_OUT_SIZE.at(i, MIXER), size(part));
            m.write(LM_BORDER_COLOR_0.at(i, MIXER), gb);
            m.write(LM_BORDER_COLOR_1.at(i, MIXER), ra);
            m.write(LM_BG_SRC_SEL.at(i, MIXER), VACANT);
            for stage in 0..=MAX_STAGE {
                let n = usize::from(stage);
                let w = |r: [Reg<u32>; 2], v: u32| m.write(r[i].at(n, STAGE), v);
                let mut source = VACANT;
                if let Some(p) = self.planes.iter().find(|p| p.stage == stage) {
                    let f = Factors::calculate(p.blend);
                    w(CONST_ALPHA, f.alpha);
                    w(OP, f.op | OUTPUT_ALPHA);
                    // Pipe type zero is DMA and rectangle zero.
                    source = (VACANT & 0xff00) | p.pipe as u32;
                } else if let Some((f, (rect, exterior))) = self
                    .fills
                    .iter()
                    .find(|f| f.stage == stage)
                    .and_then(|f| Some((f, f.half(part)?)))
                {
                    let [gb, ra] = f.color.pack();
                    let a = wide(f.color.alpha);
                    for (r, v) in FILL[i].into_iter().zip([gb, ra, size(rect), origin(rect)]) {
                        m.write(r.at(n, STAGE), v);
                    }
                    w(CONST_ALPHA, a << 16 | (0x3ff - a));
                    w(OP, 0x10100 | (u32::from(exterior) << 17) | OUTPUT_ALPHA);
                } else {
                    w(OP, 0);
                }
                w(SOURCE, source);
            }
            m.write(LM_OP_MODE.at(i, MIXER), (i as u32) << 31);
        }
        ctl.write(CTL_LAYER_ACTIVE, ((1 << count) - 1) << path.buffer());
        ctl.write(CTL_PIPE_ACTIVE, pipes.active());
        ctl.write(CTL_FETCH_PIPE_ACTIVE, pipes.active());
        Ok(flush)
    }
}
