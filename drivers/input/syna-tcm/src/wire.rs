//! TouchComm packet fields. linux: synaptics_touchcom_core_dev.h.

/// CRC-16/CCITT-FALSE, seeded with 0xffff for a new message.
pub fn crc16(mut crc: u16, bytes: &[u8]) -> u16 {
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    crc
}

/// Remainder of the first 26 MSB-first bits with polynomial x⁶+x+1.
pub const fn crc6(header: [u8; 4]) -> u8 {
    let mut v = u32::from_be_bytes(header);
    let mut crc = 0x3fu8;
    let mut n = 0;
    while n < 26 {
        let input = (v >> 31) as u8;
        let tap = (crc >> 5) ^ input;
        crc = ((crc << 1) & 63) ^ (tap * 3);
        n += 1;
        v <<= 1;
    }
    crc
}

/// Primary-host TouchComm v2 packet.
pub const fn header(code: u8, length: u16, sequence: bool) -> [u8; 4] {
    let [lo, hi] = length.to_le_bytes();
    let mut h = [code, lo, hi, (sequence as u8) << 6];
    h[3] |= crc6(h);
    h
}

/// Check a header independently of the sequence.
pub const fn valid(h: [u8; 4]) -> bool {
    crc6(h) == h[3] & 63
}

/// Length field in a v2 header.
pub const fn length(h: [u8; 4]) -> usize {
    u16::from_le_bytes([h[1], h[2]]) as usize
}

/// Little-endian report fields may cross byte boundaries.
pub fn bits(data: &[u8], offset: usize, width: u8) -> Option<u32> {
    if width == 0 || width > 32 {
        return None;
    }
    let bit = offset % 8;
    let n = (bit + usize::from(width)).div_ceil(8);
    let src = data.get(offset / 8..)?.get(..n)?;
    let mut raw = 0u64;
    for (i, &v) in src.iter().enumerate() {
        raw |= u64::from(v) << (8 * i);
    }
    Some(((raw >> bit) & ((1u64 << width) - 1)) as u32)
}

/// Each v1 continuation has a two-byte prefix followed by the next
/// bytes of the payload and its trailer. The wire bounds these to a
/// 16-bit payload, at most five trailer bytes and a four-byte minimum
/// packet. The returned ranges address the two destination slices.
pub(crate) fn continuation(
    capacity: usize,
    len: usize,
    tail: usize,
    offset: usize,
) -> (core::ops::Range<usize>, core::ops::Range<usize>) {
    let next = offset + (len + tail - offset).min(capacity - 2);
    let start = offset.min(len);
    let stop = next.min(len);
    (start..stop, (offset - start)..(next - stop))
}
