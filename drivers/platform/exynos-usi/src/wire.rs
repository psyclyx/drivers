//! Timing words and field arithmetic.

/// Exynos5 standard, fast and fast-plus timing fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    /// `FS3[23:16]`.
    pub div: u8,
    /// `FS2[7:0]`.
    pub high: u8,
    /// `FS1[23:16]`.
    pub hold: u8,
}
fn unary(n: u32) -> u8 {
    0xff_u8.checked_shl(n).unwrap_or(0)
}

/// linux: exynos5_i2c_set_timing. The 950 kHz bus uses
/// the 17-sample path. Reject an unrepresentable divider or hold time.
pub fn timing(input: u32, hz: u32) -> Option<Timing> {
    if !(100_000..=1_000_000).contains(&hz) {
        return None;
    }
    let sample = if hz > 900_000 { 17 } else { 16 };
    let div = input / (sample * hz);
    if div > 255 {
        return None;
    }
    let denom = 10 * (div + 1);
    let mhz = input / 1_000_000;
    let (high, hold) = if hz == 100_000 {
        (25 * mhz, 25 * mhz)
    } else if hz <= 400_000 {
        let n = (u64::from(input) * 9 / 1_000_000) as u32;
        (n, n)
    } else {
        (mhz * 35 / 10, mhz * 4)
    };
    Some(Timing {
        div: div as u8,
        high: unary(high / denom),
        hold: unary((hold / denom).checked_sub(1)?),
    })
}

/// linux: exynos_serial_getclk and exynos_serial_set_termios.
/// Pick the closer fraction without carrying into the next integer.
pub fn baud(input: u32, rate: u32) -> Option<(u16, u8)> {
    let mut div = input.checked_div(rate)?;
    if !(16..=0x0010_000f).contains(&div) {
        return None;
    }
    if div & 15 != 15 && rate.abs_diff(input / div) > rate.abs_diff(input / (div + 1)) {
        div += 1;
    }
    Some((((div >> 4) - 1) as u16, (div & 15) as u8))
}

/// HSI2C_AUTO_CONF before the MASTER_RUN edge.
pub const fn automatic(len: u16, read: bool, stop: bool) -> u32 {
    (len as u32) | ((read as u32) << 16) | ((stop as u32) << 17)
}

/// PIO channel width, FIFO width and byte swapping. The FIFO receives
/// little-endian register loads. Byte and halfword swapping on both paths
/// presents wide big-endian words in the caller's original byte order.
/// linux: spi-s3c64xx.c s3c64xx_spi_config and s3c64xx_spi_hwinit.
pub const fn spi_words(word: spi::Word) -> (u32, u32) {
    use spi::Word;
    let size = match word {
        Word::Byte => 0,
        Word::Be16 | Word::Le16 => 1,
        Word::Be32 | Word::Le32 => 2,
    };
    let swap = match word {
        Word::Be16 => 0x55,
        Word::Be32 => 0xdd,
        _ => 0,
    };
    let mode = size << 29 | (0x3ff << 19) | (size << 17);
    (mode, swap)
}

/// Hardware FIFO on the USIv2 SPI controller, in bytes.
pub const FIFO_BYTES: usize = 64;

/// A contiguous SPI chunk, limited by the DMA buffers and PACKET_CNT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet {
    /// Number of bytes handled by this submission.
    pub bytes: u32,
    /// Word count without the enable bit.
    pub words: u16,
    /// Request width in bytes.
    pub width: u8,
    /// Beats per request, one or four for DMA, zero for FIFO.
    pub burst: u8,
}
/// linux: s3c64xx_spi_transfer_one_message(), enable_datapath().
pub const fn packet(word: spi::Word, remaining: usize, capacity: usize) -> Option<Packet> {
    let width = word.bytes();
    let space = capacity / width;
    let fit = if space < remaining { space } else { remaining };
    let n = if fit > u16::MAX as usize {
        u16::MAX as usize
    } else {
        fit
    };
    if n == 0 {
        return None;
    }
    let bytes = n * width;
    let burst = if bytes <= FIFO_BYTES {
        0
    } else if n.is_multiple_of(4) {
        4
    } else {
        1
    };
    Some(Packet {
        bytes: bytes as u32,
        words: n as u16,
        width: width as u8,
        burst,
    })
}
