//! Factory calibration bit routing. linux: cs35l41-tables.c otp_map_1,
//! otp_map_2, cs35l41_trim_cache_regs and cs35l41.c cs35l41_otp_unpack.
//! Source bits are numbered LSB first after big-endian bus decoding.
use cirrus_dsp::Register;
/// Chip trim layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Map {
    /// OTP IDs 1 and 8.
    First,
    /// OTP IDs 2, 3 and 6 include the VMON polarity bit.
    Second,
}

impl Map {
    /// Resolve OTPID before unlocking protected registers.
    pub const fn parse(id: u32) -> Option<Self> {
        match id {
            1 | 8 => Some(Self::First),
            2 | 3 | 6 => Some(Self::Second),
            _ => None,
        }
    }
}
/// One masked write, collecting all fields of a register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trim {
    /// Destination register.
    pub reg: Register,
    /// Writable bits.
    pub mask: u32,
    /// Value aligned to the mask.
    pub value: u32,
}

/// One destination per cached trim word, in trim cache order.
pub(crate) const COUNT: usize = 38;
type Fields = &'static [(u16, u8, u8)];
// Destination, then (OTP source bit, destination shift, field width).
const ROUTES: [(usize, Fields); COUNT] = [
    (0x2030, &[(80, 0, 4), (84, 7, 1)]),
    (0x208c, &[(85, 24, 6)]),
    (0x2090, &[(91, 14, 4), (95, 10, 4)]),
    (0x300c, &[(99, 11, 4)]),
    (0x394c, &[(103, 23, 2)]),
    (
        0x3950,
        &[(105, 0, 7), (112, 8, 7), (119, 16, 8), (127, 24, 8)],
    ),
    (
        0x3954,
        &[(135, 0, 7), (142, 8, 7), (149, 16, 8), (157, 24, 8)],
    ),
    (
        0x3958,
        &[(165, 0, 7), (172, 8, 7), (179, 16, 8), (187, 24, 8)],
    ),
    (
        0x395c,
        &[(195, 0, 7), (202, 8, 7), (209, 16, 8), (217, 24, 8)],
    ),
    (
        0x416c,
        &[(225, 0, 8), (240, 8, 8), (258, 16, 12), (270, 28, 1)],
    ),
    (0x4160, &[(233, 0, 7), (248, 16, 10)]),
    (
        0x4170,
        &[
            (271, 0, 6),
            (277, 6, 1),
            (278, 8, 6),
            (284, 14, 1),
            (285, 16, 9),
        ],
    ),
    (0x4360, &[(294, 0, 5), (299, 6, 9)]),
    (
        0x4448,
        &[(308, 0, 8), (316, 8, 8), (324, 16, 8), (332, 24, 8)],
    ),
    (0x444c, &[(340, 0, 3)]),
    (
        0x6e30,
        &[(343, 0, 5), (348, 8, 5), (353, 16, 5), (358, 24, 5)],
    ),
    (
        0x6e34,
        &[(363, 0, 5), (368, 8, 5), (373, 16, 5), (378, 24, 5)],
    ),
    (
        0x6e38,
        &[(383, 0, 5), (388, 8, 5), (393, 16, 5), (398, 24, 5)],
    ),
    (
        0x6e3c,
        &[(403, 0, 5), (408, 8, 5), (413, 16, 5), (418, 24, 5)],
    ),
    (
        0x6e40,
        &[(423, 0, 5), (428, 8, 5), (433, 16, 5), (438, 24, 5)],
    ),
    (0x6e44, &[(443, 0, 5)]),
    (0x6e48, &[(448, 0, 10), (458, 10, 10), (468, 20, 10)]),
    (0x6e4c, &[(478, 0, 10), (488, 10, 10), (498, 20, 10)]),
    (0x6e50, &[(508, 0, 10), (518, 10, 10), (528, 20, 10)]),
    (0x6e54, &[(538, 0, 10), (548, 10, 10), (558, 20, 10)]),
    (0x6e58, &[(568, 0, 10), (578, 10, 10), (588, 20, 10)]),
    (0x6e5c, &[(598, 0, 10), (608, 10, 10), (618, 20, 10)]),
    (0x6e60, &[(628, 0, 10), (638, 10, 10), (648, 20, 10)]),
    (0x6e64, &[(658, 0, 10)]),
    (0x7418, &[(668, 7, 5)]),
    (0x741c, &[(673, 0, 5), (678, 11, 4), (682, 19, 4)]),
    (0x7434, &[(686, 17, 1), (687, 18, 7)]),
    (0x7068, &[(694, 0, 9)]),
    (0x410c, &[(703, 7, 1)]),
    (0x400c, &[(704, 0, 7)]),
    (0x4000, &[(711, 11, 1)]),
    (
        0x01_7040,
        &[(712, 0, 8), (720, 8, 8), (728, 16, 8), (736, 24, 8)],
    ),
    (0x01_7044, &[(744, 0, 24)]),
];
pub(crate) fn registers() -> impl Iterator<Item = Register> {
    ROUTES.iter().map(|&(reg, _)| Register::new(reg))
}
/// Extract a field of up to 32 bits including cross-word fields.
#[inline]
pub fn bits(words: &[u32; 32], bit: u16, width: u8) -> Option<u32> {
    if width == 0 || width > 32 || usize::from(bit) + usize::from(width) > 1024 {
        return None;
    }
    let i = usize::from(bit / 32);
    let start = bit % 32;
    let low = u64::from(words[i]);
    let high = u64::from(words.get(i + 1).copied().unwrap_or(0));
    Some((((low | (high << 32)) >> start) & ((1u64 << width) - 1)) as u32)
}
/// Walk the 99 fields from bit 80 through 767. The extra bit in map
/// one still consumes its position in OTP but has no destination.
pub fn decode(words: &[u32; 32], map: Map) -> impl Iterator<Item = Trim> + '_ {
    ROUTES.iter().filter_map(move |&(addr, fields)| {
        if map == Map::First && addr == 0x4000 {
            return None;
        }
        let mut mask = 0;
        let mut value = 0;
        for &(bit, shift, width) in fields {
            mask |= ((1u32 << width) - 1) << shift;
            value |= bits(words, bit, width)? << shift;
        }
        Some(Trim {
            reg: Register::new(addr),
            mask,
            value,
        })
    })
}
