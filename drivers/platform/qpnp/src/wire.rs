//! Encodings common to controls and diagnostics.
use gpio::Bias;
/// PM6350 Gen2 debounce. 2^code ticks at 16384 Hz.
/// linux: qpnp_pon_set_dbc.
pub const fn debounce(us: u32) -> u8 {
    let clamped = if us < 62 {
        62
    } else if us > 250_000 {
        250_000
    } else {
        us
    };
    ((clamped << 14) / 1_000_000).ilog2() as u8
}
/// Effective debounce interval read back in whole microseconds.
/// linux: qpnp_pon_get_dbc(). Scale the ticks before dividing so all
/// four-bit codes have a well-defined result.
#[must_use]
pub const fn debounce_us(ctrl: u8) -> u32 {
    ((1_000_000u64 << (ctrl & 15)) >> 14) as u32
}
/// Round up to the 8 mV step, in the LDO's millivolt units.
pub const fn ldo(uv: u32) -> Option<u16> {
    if uv < 1_504_000 || uv > 3_544_000 {
        return None;
    }
    Some((uv.div_ceil(8000) * 8) as u16)
}
/// Pull up is the standard 30 µA source.
pub const fn pull(b: Bias) -> u8 {
    match b {
        Bias::Up => 0,
        Bias::Down => 4,
        Bias::None => 5,
    }
}
/// Gen2 status contains an alarm state rather than a direct stage.
pub const fn stage(gen2: bool, status: u8) -> u8 {
    if gen2 {
        [0, 1, 1, 2, 2, 3, 3, 3][((status >> 4) & 7) as usize]
    } else {
        status & 3
    }
}
/// Threshold temperatures in milli-degrees Celsius for the three stages.
pub const fn thresholds(revised: bool, control: u8) -> [u32; 3] {
    let offset = ((control & 3) as u32) * 5000;
    if revised {
        [90_000 + offset, 110_000 + offset, 140_000 + offset]
    } else {
        [105_000 + offset, 125_000 + offset, 145_000 + offset]
    }
}
/// Test an entire SDAM range before issuing its first command.
pub const fn range(size: u8, start: u8, len: usize) -> bool {
    start >= 0x40
        && len > 0
        && len <= 256 - start as usize
        && (start as usize + len) <= 0x40 + size as usize
}
