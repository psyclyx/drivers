//! Per-frame register program. Follow `is-hw-api-mcscaler-v11_0.c`
//! and `is-hw-common-dma.c`. Disable omitted ports on every submission.
use crate::{
    Bchs, Compression, Pixel, Source, Stage,
    job::{Command, Port},
    regs as r,
};
use exynos_color::{HORIZONTAL, VERTICAL, tap};
use hw::Reg;
use pablo_cmdq::{
    Program, Result, Sink,
    detail::End,
    dma::{self, Channel},
    wire::Addressing,
};

type Word = Reg<u32>;
const fn size([w, h]: [u32; 2]) -> u32 {
    (w << 16) | h
}
fn gains([lo, hi]: [i16; 2]) -> u32 {
    let signed = |v: i16| u32::from(v.cast_unsigned());
    signed(lo) | (signed(hi) << 16)
}
fn clamp([lo, hi]: [u16; 2]) -> u32 {
    (u32::from(hi) << 16) | u32::from(lo)
}

/// Nine phases, two coefficients per register, signed eleven-bit taps.
/// Chroma horizontal pairs occupy the first half of each four-word group.
fn taps<const N: usize>(bank: &[[i16; 9]; N], phase: usize, pair: usize) -> u32 {
    tap(bank[2 * pair][phase]) | (tap(bank[2 * pair + 1][phase]) << 16)
}
fn filters(out: &mut impl Sink, stage: Stage, bank: [Word; 4], port: usize) -> Result<()> {
    let [yv, yh, cv, ch] = bank.map(|b| b.at(port, 0x100));
    let v = &VERTICAL[stage.vertical.filter];
    let h = &HORIZONTAL[stage.horizontal.filter];
    let c = &VERTICAL[stage.horizontal.filter];
    let vertical: [u32; 18] = core::array::from_fn(|i| taps(v, i / 2, i % 2));
    let horizontal: [u32; 36] = core::array::from_fn(|i| taps(h, i / 4, i % 4));
    out.consecutive(yv, &vertical)?;
    out.consecutive(yh, &horizontal)?;
    out.consecutive(cv, &vertical)?;
    for phase in 0..9 {
        for pair in 0..2 {
            out.write(ch.at(phase, 16).at(pair, 4), taps(c, phase, pair))?;
        }
    }
    Ok(())
}
fn scaler(out: &mut impl Sink, stage: Stage, port: usize, post: bool) -> Result<()> {
    let (base, bank) = if post {
        (
            r::POST_SRC,
            [r::POST_Y_V, r::POST_Y_H, r::POST_C_V, r::POST_C_H],
        )
    } else {
        (
            r::POLY_SRC,
            [r::POLY_Y_V, r::POLY_Y_H, r::POLY_C_V, r::POLY_C_H],
        )
    };
    let (x, y) = (stage.horizontal, stage.vertical);
    out.consecutive(
        base.at(port, 0x100),
        &[
            size(stage.source),
            size(stage.destination),
            x.step,
            y.step,
            x.phase,
            y.phase,
            1,
        ],
    )?;
    filters(out, stage, bank, port)
}
fn color(out: &mut impl Sink, c: Bchs, i: usize) -> Result<()> {
    let [cb_cb, cb_cr, cr_cb, cr_cr] = c.chroma;
    out.consecutive(
        r::LUMA.at(i, 0x100),
        &[
            (u32::from(c.offset) << 16) | u32::from(c.gain),
            gains([cb_cb, cb_cr]) & 0x7fff_7fff,
            gains([cr_cb, cr_cr]) & 0x7fff_7fff,
            clamp(c.luma_limits),
            clamp(c.chroma_limits),
        ],
    )
}
impl Port<'_> {
    fn scaling(&self, out: &mut impl Sink, i: usize) -> Result<()> {
        let o = self.output;
        out.write(
            r::POLY_POS.at(i, 0x100),
            size([o.crop.x1.cast_unsigned(), o.crop.y1.cast_unsigned()]),
        )?;
        scaler(out, self.scale.poly, i, false)?;
        if let Some(post) = self.scale.post {
            scaler(out, post, i, true)?;
        }
        if let Some(c) = o.color {
            color(out, c, i)?;
        }
        out.write(
            r::CONV420.at(i, 0x100),
            u32::from(o.format.pixel.subsample()),
        )?;
        out.write(r::BCHS.at(i, 0x100), u32::from(o.color.is_some()))
    }
    fn writeback(&self, out: &mut impl Sink, ch: Channel, i: usize) -> Result<()> {
        let o = self.output;
        let f = o.format;
        let compressed = f.compression != Compression::None;
        let count = o.buffers.len();
        ch.write(out, dma::COMP_CONTROL, f.compression.control())?;
        ch.write(out, dma::DATA_FORMAT, f.pixel.selector())?;
        ch.write(out, dma::MONO_MODE, u32::from(f.pixel == Pixel::Gray8))?;
        ch.write(out, dma::WIDTH, o.width)?;
        ch.write(out, dma::HEIGHT, o.height)?;
        out.write(r::FLIP.at(i, 0x200), o.flip as u32)?;
        out.write(r::ALPHA.at(i, 0x200), u32::from(o.alpha))?;
        out.write(r::DITHER.at(i, 0x20), f.pixel.dither())?;
        out.write(r::SUB_FRAME.at(i, 0x20), (1 << count) - 1)?;
        if i < 2 {
            ch.write(out, dma::COMP_LOSSY, 0)?;
        }
        for plane in 0..if compressed { 2 } else { 3 } {
            let pitch = self.layout.pitch[plane];
            ch.write(out, dma::IMG_STRIDE.at(plane, 4), pitch)?;
            if compressed {
                ch.write(
                    out,
                    dma::HEADER_STRIDE.at(plane, 4),
                    self.layout.pitch[plane + 2],
                )?;
            }
            if pitch > 0 {
                for (slot, addr) in self.addresses[..count].iter().enumerate() {
                    ch.image(out, plane as u8, slot as u8, addr[plane])?;
                    if compressed {
                        ch.header(out, plane as u8, slot as u8, addr[plane + 2])?;
                    }
                }
            }
        }
        Ok(())
    }
}
impl Command<'_> {
    fn flow(&self, out: &mut impl Sink) -> Result<()> {
        let mut master = 0;
        let mut heights = 0;
        for (i, p) in self.ports[3..].iter().enumerate() {
            if let Some(port) = p
                && let Some(flow) = port.flow
            {
                out.consecutive(
                    r::FLOW_CONFIG.at(i, 0x1c),
                    &[
                        flow.control,
                        flow.totals[0],
                        flow.rows[0],
                        flow.totals[1],
                        flow.rows[1],
                        flow.totals[2],
                        flow.rows[2],
                    ],
                )?;
                master |= u32::from(port.output.port) << (i * 4);
                heights |= port.output.height << (i * 16);
            }
        }
        if master != 0 {
            out.write(r::FLOW_RESET, 1)?;
            out.write(r::FLOW_START, 0)?;
            out.write(r::FLOW_MASTER, master)?;
            out.write(r::FLOW_HEIGHT, heights)?;
        }
        out.write(
            r::FLOW_MODE,
            match master {
                0 => 0,
                3 => 2,
                _ => 1,
            },
        )
    }
    fn input(&self, out: &mut impl Sink) -> Result<()> {
        let input = self.job.input;
        let extent = [input.width, input.height];
        out.write(r::IN_WIDTH, input.width)?;
        out.write(r::IN_HEIGHT, input.height)?;
        out.write(r::FRO, u32::from(self.count > 1))?;
        out.write(r::MONO, u32::from(input.mono))?;
        let config = match input.source {
            Source::Upstream | Source::Recompose { .. } => 1,
            Source::Incrementing(seed) => 0x61 | (u32::from(seed) << 16),
        };
        out.write(r::FIFO_CONFIG, config)?;
        out.write(r::FIFO_INTERVALS, 0x2d)?;
        out.write(r::FIFO, 1)?;
        out.write(r::DJAG_SIZE, size(extent))?;
        out.write(r::PREFILTER_SIZE, size(extent))?;
        let reader = Channel::new(r::HF, Addressing::Bits36)?;
        if let Source::Recompose { detail, weight, .. } = input.source {
            // linux: is_hw_mcsc_update_djag_register and is_scaler_set_hf_config.
            let ratio = detail.expansion();
            let target = size(detail.high());
            out.consecutive(
                r::DJAG_PS,
                &[0, size(extent), target, ratio, ratio, 0, 0, 1],
            )?;
            out.consecutive(r::RECOM_WEIGHT, &[u32::from(weight), target, 0, target])?;
            out.consecutive(r::RECOM_RADIAL, &[0; 7])?;
            out.write(r::DJAG, (1 << 10) | 3)?;
            out.write(r::RECOM_CTRL, 1)?;
            detail.emit(out, reader, End::Reader, self.detail_address)
        } else {
            reader.write(out, dma::VOTF_EN, 0)?;
            out.write(r::HF, 0)?;
            out.write(r::RECOM_CTRL, 0)?;
            out.write(r::DJAG, 0)
        }
    }
}
impl Program for Command<'_> {
    fn emit(&self, out: &mut impl Sink) -> Result<()> {
        self.input(out)?;
        self.flow(out)?;
        if self
            .ports
            .iter()
            .flatten()
            .any(|p| matches!(p.output.format.pixel, Pixel::Rgb(_)))
        {
            // Shared full-range 4:2:2 conversion. Register pair ordering
            // follows is_scaler_set_wdma_rgb_coefficient.
            out.consecutive(
                r::RGB_OFFSET,
                &[
                    0,
                    gains([0, 512]),
                    gains([512, 738]),
                    gains([-286, -82]),
                    gains([942, 512]),
                    0,
                ],
            )?;
        }
        out.write(r::SRAM, 0)?;
        out.write(r::SRAM.at(1, 0x20), self.sram)?;
        for (i, p) in self.ports.iter().enumerate() {
            let ch = Channel::new(r::WRITE.at(i, 0x200), Addressing::Bits36)?;
            if let Some(port) = p {
                port.scaling(out, i)?;
                port.writeback(out, ch, i)?;
            }
            out.write(r::POLY_CTRL.at(i, 0x100), u32::from(p.is_some()))?;
            if i < 3 {
                out.write(
                    r::POST_CTRL.at(i, 0x100),
                    u32::from(p.as_ref().is_some_and(|p| p.scale.post.is_some())),
                )?;
            }
            ch.write(
                out,
                dma::VOTF_EN,
                u32::from(p.as_ref().is_some_and(|p| p.flow.is_some())),
            )?;
            ch.write(out, dma::ENABLE, u32::from(p.is_some()))?;
        }
        Ok(())
    }
}
