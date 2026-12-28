//! Two DSC 1.2 encoders which share one output stream.
//! linux: sde_hw_dsc_1_2.c and sde_encoder_dce.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    regs::{
        CTL_DSC_ACTIVE, DSC_4HS_MERGE_CFG, DSC_4HS_MERGE_EN, DSC_CFG, DSC_CMN_MAIN_CNF, DSC_CTL,
        DSC_FLATNESS_QP, DSC_HRD_DELAYS, DSC_MAIN_CONF, DSC_MISC_SIZE, DSC_PICTURE_SIZE,
        DSC_RC_BUF_THRESH, DSC_RC_CONFIG, DSC_RC_MAX_QP, DSC_RC_MIN_QP, DSC_RC_MODEL_SIZE,
        DSC_RC_OFFSETS_1, DSC_RC_OFFSETS_2, DSC_RC_OFFSETS_3, DSC_RC_OFFSETS_4,
        DSC_RC_RANGE_BPG_OFFSETS, DSC_RC_SCALE, DSC_RC_SCALE_INC_DEC, DSC_SLICE_SIZE,
        DSC1_RC_BUF_THRESH, DSC1_RC_MAX_QP, DSC1_RC_MIN_QP, DSC1_RC_RANGE_BPG_OFFSETS, ENC_DF_CTRL,
        ENCODER, WRAPPER,
    },
};
use dsc::{Config, Version};
use hw::Mmio;

const BAD: Error = Error::Invalid(Invalid::Compression);
/// Last output buffer address with one soft slice per encoder.
/// linux: _dsc_calc_ob_max_addr.
const LAST_ADDRESS: u32 = 1199;

/// Lines buffered before the first output, for one slice per encoder.
/// linux: sde_dsc_populate_dsc_private_params, _dce_dsc_initial_line_calc.
pub fn initial_lines(c: Config) -> Result<u32> {
    let g = c.geometry;
    if g.slices().map_err(|_| BAD)? != 2 {
        return Err(Error::Unsupported(Unsupported::Mode));
    }
    // DSC 1.1 streams use other pipeline delays and are not needed here.
    if c.version != Version::V1_2 {
        return Err(Error::Unsupported(Unsupported::Mode));
    }
    let width = u32::from(g.slice_width);
    // Initial transmit delay, pipeline latency, three multiplexers of
    // 44 + 48 - 1 cycles plus two, and the output buffer delay. The second
    // encoder waits for one more slice.
    let base = 512 + 28 + 3 * 93 + 79;
    let lines = (base + width).div_ceil(width);
    if lines > 255 {
        return Err(BAD);
    }
    Ok(lines)
}

/// Pack five fields of a table into one word.
fn five(v: &[u8], bits: usize) -> u32 {
    v.iter()
        .enumerate()
        .fold(0, |w, (i, &b)| w | (u32::from(b) << (bits * i)))
}

pub(crate) fn program(m: &impl Mmio, c: Config) -> Result<()> {
    let p = c.pack().map_err(|_| BAD)?;
    let byte = |i: usize| u32::from(p[i]);
    let word = |i: usize| (byte(i) << 8) | byte(i + 1);
    let lines = initial_lines(c)?;
    let depth = u32::from(c.profile.depth());
    // Split display and multiplexed output, one soft slice per encoder.
    m.write(DSC_CMN_MAIN_CNF, 3 | (1 << 7));
    for i in 0..2 {
        for (r, v) in [
            (
                ENC_DF_CTRL,
                lines | (LAST_ADDRESS << 18) | (u32::from(depth > 8) << 12),
            ),
            (
                DSC_MAIN_CONF,
                ((byte(0) & 15) << 28)
                    | (((byte(4) >> 5) & 1) << 20)
                    | ((word(4) & 0x3ff) << 10)
                    | ((byte(3) & 15) << 6)
                    | (((byte(4) >> 4) & 1) << 4)
                    | (byte(3) >> 4),
            ),
            (DSC_PICTURE_SIZE, word(8) | (word(6) << 16)),
            (DSC_SLICE_SIZE, word(12) | (word(10) << 16)),
            (DSC_MISC_SIZE, word(14)),
            (DSC_HRD_DELAYS, (word(16) & 0x3ff) | (word(18) << 16)),
            (DSC_RC_SCALE, byte(21) & 63),
            (DSC_RC_SCALE_INC_DEC, word(22) | ((word(24) & 0x7ff) << 16)),
            (DSC_RC_OFFSETS_1, byte(27) & 31),
            (DSC_RC_OFFSETS_2, word(28) | (word(30) << 16)),
            (DSC_RC_OFFSETS_3, word(32) | (word(34) << 16)),
            (DSC_RC_OFFSETS_4, 0),
            (
                DSC_FLATNESS_QP,
                (byte(36) & 31) | ((byte(37) & 31) << 5) | ((2 << (depth - 8)) << 10),
            ),
            (DSC_RC_MODEL_SIZE, word(38)),
            (
                DSC_RC_CONFIG,
                (byte(40) & 15)
                    | ((byte(41) & 31) << 8)
                    | ((byte(42) & 31) << 13)
                    | ((byte(43) >> 4) << 20)
                    | ((byte(43) & 15) << 24),
            ),
        ] {
            m.write(r.at(i, ENCODER), v);
        }
        let [thresholds, low, high, offsets] = [
            [
                DSC_RC_BUF_THRESH,
                DSC_RC_MIN_QP,
                DSC_RC_MAX_QP,
                DSC_RC_RANGE_BPG_OFFSETS,
            ],
            [
                DSC1_RC_BUF_THRESH,
                DSC1_RC_MIN_QP,
                DSC1_RC_MAX_QP,
                DSC1_RC_RANGE_BPG_OFFSETS,
            ],
        ][i];
        for (n, v) in p[44..58].chunks(4).enumerate() {
            m.write(thresholds.at(n, 4), five(v, 8));
        }
        let ranges = c.profile.ranges();
        for (n, r) in ranges.as_chunks::<5>().0.iter().enumerate() {
            m.write(low.at(n, 4), five(&r.map(|r| r.min), 5));
            m.write(high.at(n, 4), five(&r.map(|r| r.max), 5));
            m.write(
                offsets.at(n, 4),
                five(&r.map(|r| r.offset.cast_unsigned() & 63), 6),
            );
        }
        // Encoder on, split display, multiplexed output.
        m.write(
            DSC_CFG.at(i, WRAPPER),
            1 | (u32::from(depth == 8) << 11) | (3 << 12),
        );
        m.write(DSC_4HS_MERGE_CFG.at(i, WRAPPER), 0);
        m.write(DSC_4HS_MERGE_EN.at(i, WRAPPER), 0);
        m.write(DSC_CTL.at(i, WRAPPER), i as u32);
    }
    m.write(CTL_DSC_ACTIVE, 3);
    Ok(())
}
/// linux: sde_hw_dsc_disable and sde_hw_dsc_bind_pingpong_blk.
pub(crate) fn disable(m: &impl Mmio) {
    for i in 0..2 {
        m.write(DSC_CFG.at(i, WRAPPER), 0);
        m.write(ENC_DF_CTRL.at(i, ENCODER), 0);
        m.write(DSC_MAIN_CONF.at(i, ENCODER), 0);
        m.write(DSC_CTL.at(i, WRAPPER), 15);
    }
    m.write(CTL_DSC_ACTIVE, 0);
}
