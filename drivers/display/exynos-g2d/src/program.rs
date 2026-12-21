//! Bounded little-endian register-pair compiler.
//! linux: g2d_import_commands, g2d_prepare_layer, g2d_complete_commands.
use crate::{
    Block, Family, Format, Geometry, Image, Invalid, Job, LAYERS, Layer, Modifier, Result, Sbwc,
    Source, color, regs as r,
};
use blit::{Layout, Planes, Rect};
use hw::DmaBuffer;
use scanout::{Alpha, Range, Transform};

const TARGET: u32 = r::DESTINATION.offset as u32;
const UPDATE: u32 = r::LAYER_UPDATE.offset as u32;

/// The list generator has no callback capable of writing arbitrary
/// registers. Only typed image state and prevalidated addresses enter.
pub(crate) struct Program<'a> {
    pub(crate) job: &'a Job<'a>,
    pub(crate) geometry: &'a Geometry,
    pub(crate) family: Family,
    pub(crate) target: [u32; 4],
    pub(crate) inputs: [[u32; 4]; LAYERS],
}
pub(crate) fn addresses(planes: Planes) -> [u32; 4] {
    planes.segments.map(|s| s.addr.0 as u32)
}

impl Job<'_> {
    /// Number of register pairs including all coefficients and padding.
    pub fn commands(&self, family: Family) -> Result<usize> {
        self.count(family, &self.geometry(family)?)
    }
    pub(crate) fn count(&self, family: Family, geometry: &Geometry) -> Result<usize> {
        Program {
            job: self,
            geometry,
            family,
            target: [0; 4],
            inputs: [[0; 4]; LAYERS],
        }
        .count()
    }
}

pub(crate) fn aligned(pairs: usize) -> Option<usize> {
    if pairs == 0 || pairs > r::PAIRS {
        None
    } else {
        Some(pairs.next_multiple_of(8))
    }
}

impl Program<'_> {
    pub(crate) fn count(&self) -> Result<usize> {
        let mut n = 0;
        self.body(0, &mut |_, _| n += 1)?;
        aligned(n).ok_or_else(|| Invalid::Program.into())
    }
    pub(crate) fn write(&self, slot: usize, dma: &mut impl DmaBuffer) -> Result<u32> {
        let count = self.count()?;
        let mut cursor = slot * r::BYTES;
        let end = cursor + count * 8;
        let mut add = |offset: u32, value: u32| {
            dma.write_u64_le(cursor, u64::from(offset) | (u64::from(value) << 32));
            cursor += 8;
        };
        self.body(slot as u32, &mut add)?;
        // Every pad pair idempotently reasserts the same update mask.
        while cursor < end {
            dma.write_u64_le(
                cursor,
                u64::from(UPDATE) | (u64::from(self.geometry.update) << 32),
            );
            cursor += 8;
        }
        dma.sync_for_device(slot * r::BYTES, count * 8);
        Ok(count as u32)
    }

    fn body(&self, slot: u32, emit: &mut impl FnMut(u32, u32)) -> Result<()> {
        let job = self.job;
        let g = self.geometry;
        emit(r::SOFT_RESET.offset as u32, r::CLEAR);
        emit(r::SECURE_MODE.offset as u32, 0);
        emit(UPDATE, g.update);
        surface(TARGET, &job.target, &g.target, emit);
        let output = job.target.format;
        emit(TARGET + 0x58, 0x2200 | full(output));
        compression(TARGET, output, g.target, emit);
        for (i, l) in job.layers.iter().enumerate() {
            self.layer(i, l, emit)?;
        }
        color::csc(output, None, emit);
        let mut hdr = false;
        for (i, l) in job.layers.iter().enumerate() {
            let bank = u32::from(g.banks[i]);
            color::csc(l.format(), Some(bank), emit);
            l.hdr.program(bank, emit);
            hdr |= l.hdr.active();
            color::filters(g.scales[i], bank, emit);
        }
        if hdr && self.family != Family::Zuma {
            emit(0x3004, 1);
        }
        bind(TARGET, output, g.target, self.target, emit);
        for (i, l) in job.layers.iter().enumerate() {
            if let Source::Image(img) = l.source {
                let base = self.family.source(i).ok_or(Invalid::Layers)?;
                bind(base, img.format, g.sources[i], self.inputs[i], emit);
            }
        }
        if g.order != 0 {
            emit(r::TILE_DIRECTION_ORDER.offset as u32, g.order);
        }
        emit(r::DST_SPLIT_TILE_IDX.offset as u32, g.split);
        emit(r::HWFC_CAPTURE_IDX.offset as u32, slot);
        Ok(())
    }

    fn layer(&self, i: usize, l: &Layer<'_>, emit: &mut impl FnMut(u32, u32)) -> Result<()> {
        let base = self.family.source(i).ok_or(Invalid::Layers)?;
        let g = self.geometry;
        let mut image = match l.source {
            Source::Image(img) => img,
            Source::Solid(_) => Image::new(
                l.format(),
                l.window.width(),
                l.window.height(),
                blit::Storage::one(0),
            ),
        };
        if l.blend.alpha == Alpha::Opaque {
            image.format.pixel = image.format.pixel.opaque()?;
        }
        let fmt = image.format;
        let layout = g.sources[i];
        surface(base, &image, &layout, emit);
        let mut command = 1 | if i == 0 { 2 } else { 1 << 20 };
        let alpha = u32::from(l.blend.opacity);
        if i == 0 && alpha < 255 {
            command |= 2 << 24;
        }
        let demult = l.hdr.active() && l.blend.alpha == Alpha::Premultiplied;
        if demult {
            command |= 1 << 24;
        }
        emit(base, command);
        let color = match l.source {
            Source::Solid(argb) => {
                emit(base + 4, 1);
                argb
            }
            Source::Image(_) => {
                emit(base + 4, 0);
                0
            }
        };
        emit(base + 8, rotation(l.transform));
        rectangle(base + 0xc, l.window, emit);
        let bank = u32::from(g.banks[i]);
        let scale = g.scales[i];
        let mode = if scale.enabled(l.phase) {
            3 | (bank << 4)
        } else {
            0
        };
        emit(base + 0x48, mode);
        emit(base + 0x4c, scale.x);
        emit(base + 0x50, scale.y);
        emit(base + 0x54, u32::from(l.phase[0]));
        emit(base + 0x58, u32::from(l.phase[1]));
        emit(base + 0x5c, color);
        emit(base + 0x60, alpha * 0x0101_0101);
        let blend = match l.blend.alpha {
            Alpha::Opaque if alpha == 255 => 0x0106,
            Alpha::Coverage => 0x4_2222,
            _ => 0x4_2206,
        };
        emit(base + 0x3c, blend);
        emit(
            base + 0x88,
            if fmt.pixel.yuv() { bank | full(fmt) } else { 0 },
        );
        emit(base + 0x90, bank | (u32::from(demult) << 12));
        compression(base, fmt, layout, emit);
        Ok(())
    }
}

pub(crate) const fn rotation(t: Transform) -> u32 {
    // Reflections occur after hardware rotation. DRM defines them
    // before rotation, so a quarter-turn exchanges X and Y.
    let (x, y) = if t.rotate {
        (t.reflect_y, t.reflect_x)
    } else {
        (t.reflect_x, t.reflect_y)
    };
    (t.rotate as u32) | ((x as u32) << 4) | ((y as u32) << 5)
}

fn full(fmt: Format) -> u32 {
    u32::from(fmt.pixel.yuv() && fmt.range == Range::Full) << 4
}

fn rectangle(base: u32, r: Rect, emit: &mut impl FnMut(u32, u32)) {
    for (i, v) in [r.x1, r.y1, r.x2, r.y2].into_iter().enumerate() {
        emit(base + (i as u32) * 4, v.cast_unsigned());
    }
}

fn surface(base: u32, img: &Image, layout: &Layout, emit: &mut impl FnMut(u32, u32)) {
    let output = base == TARGET;
    let start = if output { base + 4 } else { base + 0x20 };
    let fmt = img.format;
    let stride = if fmt.pixel.yuv() || matches!(fmt.modifier, Modifier::Afbc(_)) {
        0
    } else if layout.total == 0 {
        img.width * 4
    } else {
        layout.pitch[0]
    };
    emit(start, stride);
    emit(start + 8, fmt.word());
    rectangle(start + 12, img.crop, emit);
    let size = base + if output { 0x40 } else { 0x70 };
    // AFBC input dimensions are encoded as the final pixel index.
    let bias = u32::from(!output && matches!(fmt.modifier, Modifier::Afbc(_)));
    emit(size, img.width - bias);
    emit(size + 4, img.height - bias);
}

fn compression(base: u32, fmt: Format, layout: Layout, emit: &mut impl FnMut(u32, u32)) {
    let (strides, info) = if base == TARGET {
        (0x70, 0x90)
    } else {
        (0xa0, 0xb0)
    };
    let (pitch, mode) = if let Modifier::Sbwc(s) = fmt.modifier {
        (layout.pitch, s.info())
    } else {
        ([0; 4], 0)
    };
    for (i, n) in [1, 0, 3, 2].into_iter().enumerate() {
        emit(base + strides + (i as u32) * 4, pitch[n]);
    }
    emit(base + info, mode);
}

fn bind(base: u32, fmt: Format, l: Layout, mut addr: [u32; 4], emit: &mut impl FnMut(u32, u32)) {
    let output = base == TARGET;
    let offsets = match fmt.modifier {
        Modifier::Afbc(block) => {
            let (header, payload, shape) = if output {
                (0x30, 0x34, 0x94)
            } else {
                (0x64, 0x68, 0xb4)
            };
            emit(base + header, addr[0]);
            emit(base + payload, if output { addr[1] } else { addr[0] });
            if block == Block::Wide {
                emit(base + shape, 1);
            }
            return;
        }
        Modifier::Sbwc(mode) => {
            if mode != Sbwc::Lossless {
                addr[1] = addr[0];
                addr[3] = addr[2];
            }
            if output {
                [0x34, 0x30, 0x54, 0x50]
            } else {
                [0x68, 0x64, 0x84, 0x80]
            }
        }
        _ => {
            if fmt.pixel.index() == 9 {
                emit(base + if output { 0x60 } else { 0xac }, l.pitch[1]);
            }
            if output {
                [0, 0x50, 0x54, 0]
            } else {
                [0x1c, 0x80, 0x84, 0]
            }
        }
    };
    for (i, offset) in offsets.into_iter().enumerate() {
        if l.bytes[i] != 0 || matches!(fmt.modifier, Modifier::Sbwc(_)) {
            emit(base + offset, addr[i]);
        }
    }
}
