//! Pure command fields. linux: msm-geni-se.c, spi-msm-geni.c,
//! i2c-msm-geni.c, msm_geni_serial.c.

/// `geni_se_clk_freq_match` with one caller-selected clock. Ceiling
/// division ensures that serial clock never exceeds the target.
pub const fn clock(source: u32, hz: u32) -> Option<u32> {
    if source == 0 || hz == 0 {
        return None;
    }
    encode_clock(source.div_ceil(hz))
}

pub(crate) const fn encode_clock(div: u32) -> Option<u32> {
    if div == 0 || div > 0xfff {
        None
    } else {
        Some((div << 4) | 1)
    }
}

/// `geni_i2c_clk_map` for 19.2 MHz. Returns main clock and SCL counters.
/// Later kernels keep this table as `geni_i2c_hub_clk_map` for engines
/// whose I²C sequencer is hardware rather than firmware.
pub const fn i2c_timing(hz: u32) -> Option<(u32, u32)> {
    Some(encode_i2c(match hz {
        100_000 => (7, 10, 11, 26),
        400_000 => (2, 7, 10, 24),
        1_000_000 => (1, 3, 9, 18),
        _ => return None,
    }))
}

/// `geni_i2c_clk_map` of the SM8850 kernel, for firmware sequencers.
pub const fn i2c_timing_sm8850(hz: u32) -> Option<(u32, u32)> {
    Some(encode_i2c(match hz {
        100_000 => (7, 10, 11, 26),
        400_000 => (2, 5, 11, 22),
        1_000_000 => (1, 2, 8, 18),
        _ => return None,
    }))
}

const fn encode_i2c((d, high, low, cycle): (u32, u32, u32, u32)) -> (u32, u32) {
    (d << 4 | 1, high << 20 | low << 10 | cycle)
}

/// `se_get_packing_config(8,4,msb_first)` for a little-endian FIFO.
/// Each 10-bit vector encodes start, direction, width minus one and STOP.
pub const fn packing(msb_first: bool) -> [u32; 2] {
    let v = if msb_first { 0xfe } else { 0x0e };
    [v | ((v + 0x100) << 10), (v + 0x200) | ((v + 0x301) << 10)]
}

/// M_CMD0 for one message. `STOP_STRETCH` holds the bus for the next START.
pub const fn i2c_command(addr: u8, read: bool, more: bool) -> u32 {
    ((1 + read as u32) << 27) | ((addr as u32 & 127) << 9) | ((more as u32) << 2)
}

/// Number of words in a FIFO snapshot.
pub const fn rx_words(status: u32, depth: u8) -> Option<usize> {
    let words = (status & 0x01ff_ffff) as usize;
    if words > depth as usize {
        return None;
    }
    Some(words)
}

/// Number of valid bytes in a FIFO snapshot, including RX_LAST.
/// The final count of zero denotes four bytes.
pub const fn rx_bytes(status: u32, depth: u8) -> Option<usize> {
    let Some(words) = rx_words(status, depth) else {
        return None;
    };
    let last = (status >> 28) & 7;
    if status >> 31 == 0 || words == 0 || last == 0 {
        return Some(words * 4);
    }
    if last > 4 {
        return None;
    }
    Some((words - 1) * 4 + last as usize)
}
