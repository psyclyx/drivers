//! Independent command decoder and register masks.
use crate::{
    Decoded, Descriptor, Frame, ModelConfig,
    image::View,
    render::{Layer, render},
};
use blit::Rect;
use blit_model::Mappings;
use exynos_g2d::Family;
use sim::Ctx;
use std::collections::BTreeMap;

pub(super) struct Registers {
    pairs: Vec<(u32, u32)>,
    shadow: BTreeMap<u32, u32>,
    first: u32,
    layers: usize,
    pub(super) hdr: bool,
}
impl Registers {
    pub(super) fn get(&self, offset: u32) -> u32 {
        self.shadow.get(&offset).copied().unwrap_or(0)
    }
    pub(super) fn required(&self, offset: u32) -> Decoded<u32> {
        self.shadow.get(&offset).copied().ok_or("absent list field")
    }
    pub(super) fn rect(&self, offset: u32) -> Decoded<Rect> {
        let r = Rect {
            x1: self.required(offset)?.cast_signed(),
            y1: self.required(offset + 4)?.cast_signed(),
            x2: self.required(offset + 8)?.cast_signed(),
            y2: self.required(offset + 12)?.cast_signed(),
        };
        if !r.is_visible() || r.x1 < 0 || r.y1 < 0 || r.x2 > 8192 || r.y2 > 8192 {
            return Err("invalid rectangle");
        }
        Ok(r)
    }
    fn load(cx: &Ctx, d: Descriptor, family: Family) -> Decoded<Self> {
        let (first, shift, max) = if family == Family::Zuma {
            (0x300, 1, 5)
        } else {
            (0x200, 0, 4)
        };
        let mut regs = Self {
            pairs: Vec::with_capacity(d.count as usize),
            shadow: BTreeMap::new(),
            first,
            layers: 0,
            hdr: false,
        };
        let mut update = 0;
        for n in 0..d.count {
            let pair = cx.read_u64_le(d.address.offset(u64::from(n) * 8));
            let (offset, value) = (pair as u32, (pair >> 32) as u32);
            if offset & 3 != 0 {
                return Err("unaligned register");
            }
            match n {
                0 if (offset, value) == (0, 4) => (),
                1 if (offset, value) == (0x30, 0) => (),
                2 if offset == 0x108 => {
                    update = value;
                    let mask = value >> shift;
                    regs.layers = mask.count_ones() as usize;
                    if regs.layers == 0
                        || regs.layers > max
                        || value != ((1 << regs.layers) - 1) << shift
                    {
                        return Err("wrong source mask");
                    }
                }
                0..=2 => return Err("invalid clear sequence"),
                _ => {
                    let allowed = match offset {
                        0x108 if value == update => u32::MAX,
                        0x120..=0x1bc => output_mask(offset - 0x120),
                        0x200..=0x7fc
                            if offset >= first && offset < first + 0x100 * regs.layers as u32 =>
                        {
                            input_mask(offset & 255)
                        }
                        0x2000..=0x208c | 0x2100..=0x2120 => 0xffff,
                        0x3000..=0x4ffc => {
                            regs.hdr = true;
                            hdr_mask(offset, family)
                        }
                        0x6000..=0x6ffc if offset & 0x1ff < 0x1b0 => 0x7ff,
                        0x8000 if value == u32::from(d.slot) => 15,
                        _ => 0,
                    };
                    if allowed == 0 || value & !allowed != 0 {
                        return Err("unknown register or reserved field");
                    }
                }
            }
            regs.shadow.insert(offset, value);
            regs.pairs.push((offset, value));
        }
        regs.required(0x8000)?;
        regs.required(0x1a4)?;
        if regs.hdr && family != Family::Zuma && regs.get(0x3004) != 1 {
            return Err("disabled HDR pipeline");
        }
        Ok(regs)
    }
}

fn input_mask(offset: u32) -> u32 {
    match offset {
        0 => 0x0310_0003,
        4 | 0xb4 => 1,
        8 => 0x31,
        0x0c | 0x10 | 0x2c | 0x30 => 0x1fff,
        0x14 | 0x18 | 0x34 | 0x38 | 0x70 | 0x74 | 0xa0 | 0xa8 => 0x3fff,
        0x1c | 0x5c | 0x60 | 0x64 | 0x68 | 0x80 | 0x84 => u32::MAX,
        0x20 => 0x1_ffff,
        0x28 => 0x335f_ffff,
        0x3c => 0x0035_ffff,
        0x48 => 0x33,
        0x4c | 0x50 => 0x3fff_ffff,
        0x54 | 0x58 | 0xa4 | 0xac => 0xffff,
        0x88 => 0x1000_0017,
        0x90 => 0x11b3,
        0xb0 => 0x1_00f1,
        _ => 0,
    }
}
fn output_mask(offset: u32) -> u32 {
    match offset {
        0 | 0x30 | 0x34 | 0x50 | 0x54 => u32::MAX,
        4 => 0x1_ffff,
        0xc => 0x337f_ffff,
        0x10 | 0x14 => 0x1fff,
        0x18 | 0x1c | 0x40 | 0x44 | 0x70 | 0x78 => 0x3fff,
        0x58 => 0xf714,
        0x60 | 0x74 | 0x7c => 0xffff,
        0x80 => 0x11,
        0x84 => 0x1_01ff,
        0x90 => 0x1_00f1,
        0x94 => 1,
        _ => 0,
    }
}
fn hdr_mask(offset: u32, family: Family) -> u32 {
    let off = offset & 0x7ff;
    if family == Family::Zuma {
        return match off {
            0 => 0x1113_0001,
            4 | 0xb0..=0xd0 => 0xffff,
            0x10..=0x5c | 0x21c..=0x278 => 0x03ff_03ff,
            0x60..=0xac => u32::MAX,
            0xd4..=0xdc | 0xf4 => 0x3fff,
            0xe0..=0xe8 => 0xfff,
            0xec | 0xf0 | 0xf8 => 0x1fff,
            0xfc..=0x1b8 => 0x1fff_1fff,
            0x1bc..=0x218 => 0x3fff_3fff,
            _ => 0,
        };
    }
    match off {
        4 if offset == 0x3004 => 1,
        8 => 0x27,
        0xc..=0x48 | 0x3d0 | 0x3d8..=0x414 => u32::MAX,
        0x4c | 0x198..=0x398 | 0x418 => 0xffff,
        0x50..=0x8c | 0x94..=0x190 => 0x03ff_03ff,
        0x90 | 0x194 => 0x3ff,
        0x39c..=0x3bc => 0x7_ffff,
        0x3c0..=0x3c8 => 0x1_ffff,
        0x3cc => 0x3fff_ffff,
        0x3d4 => 0x01ff_01ff,
        0x41c..=0x49c => 0x07ff_ffff,
        _ => 0,
    }
}

pub(super) fn execute(
    cx: &mut Ctx,
    d: Descriptor,
    maps: &Mappings,
    protected: &Mappings,
    cfg: ModelConfig,
) -> Decoded<Frame> {
    let regs = Registers::load(cx, d, cfg.family)?;
    let shift = usize::from(cfg.family == Family::Zuma);
    let target = 1 << 24;
    let allowed = target | (((1u32 << regs.layers) - 1) << shift);
    if d.protection & !allowed != 0 || d.protection != 0 && d.protection & target == 0 {
        return Err("invalid secure source or target mask");
    }
    let select = |bit| {
        if d.protection & bit != 0 {
            protected
        } else {
            maps
        }
    };
    let output = View::read(&regs, 0x120, select(target), cfg.family)?;
    let mut layers = Vec::with_capacity(regs.layers);
    for i in 0..regs.layers {
        let base = regs.first + (i as u32) * 0x100;
        let bit = 1 << (i + shift);
        let layer = Layer::read(&regs, base, select(bit), cfg.family)?;
        if layer.image.is_none() && d.protection & bit != 0 {
            return Err("protected fill layer");
        }
        if i == 0
            && layer.image.is_some()
            && (regs.layers == 5 || output.span.mode & (1 << 22) != 0)
        {
            return Err("missing solid background");
        }
        if i == 0 && layer.window.intersect(&output.span.clip) != Some(output.span.clip) {
            return Err("insufficient background");
        }
        let full = Rect::from_size(output.span.width, output.span.height);
        if layer.window.intersect(&full) != Some(layer.window) {
            return Err("destination outside frame");
        }
        layers.push(layer);
    }
    let rendered = render(cx, &output, &layers, cfg.pixels, regs.hdr)?;
    Ok(Frame {
        slot: d.slot,
        priority: d.priority,
        protection: d.protection,
        pairs: regs.pairs,
        target: output.span,
        sources: layers
            .iter()
            .map(|l| l.image.as_ref().map(|v| v.span))
            .collect(),
        rendered,
    })
}
