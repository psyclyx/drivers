//! DSC 1.1 encoder and PP0 output binding.
//! linux: sde_encoder_dce.c, sde_hw_dsc.c, sde_hw_pingpong.c.
use crate::{
    Error, Invalid, Result,
    regs::{
        DSC_BPG_OFFSET, DSC_CHUNK_SIZE, DSC_COMMON_MODE, DSC_CTL, DSC_DELAY, DSC_DSC_OFFSET,
        DSC_ENC, DSC_FIRST_LINE_BPG_OFFSET, DSC_FLATNESS, DSC_PICTURE, DSC_RANGE_BPG_OFFSET,
        DSC_RANGE_MAX_QP, DSC_RANGE_MIN_QP, DSC_RC, DSC_RC_BUF_THRESH, DSC_RC_MODEL_SIZE,
        DSC_SCALE_DEC_INTERVAL, DSC_SCALE_INC_INTERVAL, DSC_SCALE_INITIAL, DSC_SLICE,
        PP_DCE_DATA_OUT_SWAP, PP_DSC_MODE,
    },
};
use dsc::{Config, Version};
use dsi::handoff::Setup;
use hw::Mmio;

/// Latency budget for the 64-bit encoder output, 8 bpc and 8 bpp.
pub fn initial_lines(c: Config) -> Result<u32> {
    let bad = Error::Invalid(Invalid::Compression);
    let g = c.geometry;
    let slices = u32::from(g.slices().map_err(|_| bad)?);
    let width = u32::from(g.slice_width);
    if c.version != Version::V1_1 || !matches!(slices, 1 | 2) || width == 0 {
        return Err(bad);
    }
    // Pipeline latency, three substream multiplexers per slice, and
    // output buffer delay. Each mux incurs 44+48-1 cycles plus two.
    let base = 512 + 28 + 3 * 93 * slices + 79;
    let extra = if slices > 1 {
        width
    } else {
        (7 * width).div_ceil(8)
    };
    let lines = (base + extra).div_ceil(width);
    if lines > 255 {
        return Err(bad);
    }
    Ok(lines)
}
pub(crate) fn program(m: &Setup<impl Mmio>, config: Option<Config>, video: bool) -> Result<()> {
    let Some(c) = config else {
        m.set(DSC_COMMON_MODE, 7, 0)?;
        m.set(DSC_CTL, 15, 15)?;
        m.update(PP_DCE_DATA_OUT_SWAP, 1 << 18, 0)?;
        m.set(PP_DSC_MODE, 1, 0)?;
        return Ok(());
    };
    let p = c.pack().map_err(|_| Error::Invalid(Invalid::Compression))?;
    let word = |i: usize| u32::from(u16::from_be_bytes([p[i], p[i + 1]]));
    let lines = initial_lines(c)?;
    let last = (word(12) - 1) % 3;
    m.set(DSC_COMMON_MODE, 7, u32::from(video) << 2)?;
    m.write(
        DSC_ENC,
        (lines << 20) | (last << 18) | (128 << 8) | (1 << 7) | (9 << 3) | 2,
    )?;
    m.write(DSC_PICTURE, word(8) << 16 | word(6))?;
    m.write(DSC_SLICE, word(12) << 16 | word(10))?;
    m.write(DSC_CHUNK_SIZE, word(14) << 16)?;
    m.write(DSC_DELAY, word(18) << 16 | word(16))?;
    m.write(DSC_SCALE_INITIAL, u32::from(p[21]))?;
    m.write(DSC_SCALE_DEC_INTERVAL, word(24))?;
    m.write(DSC_SCALE_INC_INTERVAL, word(22))?;
    m.write(DSC_FIRST_LINE_BPG_OFFSET, u32::from(p[27]))?;
    m.write(DSC_BPG_OFFSET, word(28) << 16 | word(30))?;
    m.write(DSC_DSC_OFFSET, word(32) << 16 | word(34))?;
    m.write(
        DSC_FLATNESS,
        (2 << 10) | (u32::from(p[37]) << 5) | u32::from(p[36]),
    )?;
    m.write(DSC_RC_MODEL_SIZE, word(38))?;
    m.write(
        DSC_RC,
        (u32::from(p[43] & 15) << 18)
            | (u32::from(p[43] >> 4) << 14)
            | (u32::from(p[42]) << 9)
            | (u32::from(p[41]) << 4)
            | u32::from(p[40]),
    )?;
    for (i, &v) in p[44..58].iter().enumerate() {
        m.write(DSC_RC_BUF_THRESH.at(i, 4), u32::from(v))?;
    }
    for (i, r) in c.profile.ranges().into_iter().enumerate() {
        m.write(DSC_RANGE_MIN_QP.at(i, 4), u32::from(r.min))?;
        m.write(DSC_RANGE_MAX_QP.at(i, 4), u32::from(r.max))?;
        m.write(
            DSC_RANGE_BPG_OFFSET.at(i, 4),
            u32::from(r.offset.cast_unsigned() & 63),
        )?;
    }
    m.set(DSC_CTL, 15, 0)?;
    m.update(PP_DCE_DATA_OUT_SWAP, 1 << 18, 1 << 18)?;
    m.set(PP_DSC_MODE, 1, 1)?;
    Ok(())
}
