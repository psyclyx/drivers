//! Canonical codes and quantization. ITU-T T.81 ``B.2.4, C, K.1, K.3.
//! Numeric constants also in Linux exynos/smfc/smfc-regs.c.

use crate::{Component, Error, Result};

/// Row-major index of each DCT coefficient in zigzag order (T.81, Fig. A.6).
#[rustfmt::skip]
pub const ZIGZAG:[usize;64]=[
     0, 1, 8,16, 9, 2, 3,10,
    17,24,32,25,18,11, 4, 5,
    12,19,26,33,40,48,41,34,
    27,20,13, 6, 7,14,21,28,
    35,42,49,56,57,50,43,36,
    29,22,15,23,30,37,44,51,
    58,59,52,45,38,31,39,46,
    53,60,61,54,47,55,62,63,
];

/// Example luma and chroma quantizers, in DQT wire order (Tables K.1–K.2).
pub const QUANT: [[u8; 64]; 2] = [
    [
        16, 11, 12, 14, 12, 10, 16, 14, 13, 14, 18, 17, 16, 19, 24, 40, 26, 24, 22, 22, 24, 49, 35,
        37, 29, 40, 58, 51, 61, 60, 57, 51, 56, 55, 64, 72, 92, 78, 64, 68, 87, 69, 55, 56, 80,
        109, 81, 87, 95, 98, 103, 104, 103, 62, 77, 113, 121, 112, 100, 120, 92, 101, 103, 99,
    ],
    [
        17, 18, 18, 24, 21, 24, 47, 26, 26, 47, 99, 66, 56, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    ],
];

/// Example DC tables, luma then chroma (Tables K.3–K.4).
pub const DC: [Huffman<12>; 2] = [
    Huffman {
        counts: [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0],
        symbols: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    },
    Huffman {
        counts: [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0],
        symbols: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    },
];

/// Example AC tables, luma then chroma (Tables K.5–K.6).
pub const AC: [Huffman<162>; 2] = [
    Huffman {
        counts: [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 125],
        symbols: [
            1, 2, 3, 0, 4, 17, 5, 18, 33, 49, 65, 6, 19, 81, 97, 7, 34, 113, 20, 50, 129, 145, 161,
            8, 35, 66, 177, 193, 21, 82, 209, 240, 36, 51, 98, 114, 130, 9, 10, 22, 23, 24, 25, 26,
            37, 38, 39, 40, 41, 42, 52, 53, 54, 55, 56, 57, 58, 67, 68, 69, 70, 71, 72, 73, 74, 83,
            84, 85, 86, 87, 88, 89, 90, 99, 100, 101, 102, 103, 104, 105, 106, 115, 116, 117, 118,
            119, 120, 121, 122, 131, 132, 133, 134, 135, 136, 137, 138, 146, 147, 148, 149, 150,
            151, 152, 153, 154, 162, 163, 164, 165, 166, 167, 168, 169, 170, 178, 179, 180, 181,
            182, 183, 184, 185, 186, 194, 195, 196, 197, 198, 199, 200, 201, 202, 210, 211, 212,
            213, 214, 215, 216, 217, 218, 225, 226, 227, 228, 229, 230, 231, 232, 233, 234, 241,
            242, 243, 244, 245, 246, 247, 248, 249, 250,
        ],
    },
    Huffman {
        counts: [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 119],
        symbols: [
            0, 1, 2, 3, 17, 4, 5, 33, 49, 6, 18, 65, 81, 7, 97, 113, 19, 34, 50, 129, 8, 20, 66,
            145, 161, 177, 193, 9, 35, 51, 82, 240, 21, 98, 114, 209, 10, 22, 36, 52, 225, 37, 241,
            23, 24, 25, 26, 38, 39, 40, 41, 42, 53, 54, 55, 56, 57, 58, 67, 68, 69, 70, 71, 72, 73,
            74, 83, 84, 85, 86, 87, 88, 89, 90, 99, 100, 101, 102, 103, 104, 105, 106, 115, 116,
            117, 118, 119, 120, 121, 122, 130, 131, 132, 133, 134, 135, 136, 137, 138, 146, 147,
            148, 149, 150, 151, 152, 153, 154, 162, 163, 164, 165, 166, 167, 168, 169, 170, 178,
            179, 180, 181, 182, 183, 184, 185, 186, 194, 195, 196, 197, 198, 199, 200, 201, 202,
            210, 211, 212, 213, 214, 215, 216, 217, 218, 226, 227, 228, 229, 230, 231, 232, 233,
            234, 242, 243, 244, 245, 246, 247, 248, 249, 250,
        ],
    },
];

/// A canonical JPEG Huffman table. N is 12 for DC and 162 for AC.
/// Only the prefix of [`Self::symbols`] named by [`Self::counts`] matters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Huffman<const N: usize> {
    /// Counts of codes of length 1 through 16.
    pub counts: [u8; 16],
    /// Symbols sorted by increasing code length and value.
    pub symbols: [u8; N],
}

impl<const N: usize> Huffman<N> {
    /// Total number of codes, prior to validation.
    #[inline]
    pub fn len(&self) -> usize {
        self.counts.iter().map(|&n| usize::from(n)).sum()
    }

    /// Whether the table defines no codes.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.counts == [0; 16]
    }

    /// Check the prefix tree, the unused all-ones code and the baseline
    /// symbol alphabet. Duplicate symbols would make encoding ambiguous.
    pub fn validate(&self) -> Result<()> {
        let mut remaining = 1u32;
        for &count in &self.counts {
            remaining = next_level(remaining, count).ok_or(Error::Table)?;
        }
        let n = self.len();
        if n == 0 || n > N {
            return Err(Error::Table);
        }
        let mut seen = [0u32; 8];
        for &s in &self.symbols[..n] {
            let legal = match N {
                12 => s <= 11,
                162 => matches!(s, 0 | 0xf0) || matches!(s & 15, 1..=10),
                _ => false,
            };
            let word = &mut seen[usize::from(s >> 5)];
            let mask = 1 << (s & 31);
            if !legal || *word & mask != 0 {
                return Err(Error::Table);
            }
            *word |= mask;
        }
        Ok(())
    }

    // Only called after validate. A missing symbol is legitimate with a
    // sparse optimized table, and must fail instead of emitting a hole.
    pub(crate) fn code(&self, symbol: u8) -> Result<(u16, u8)> {
        let mut first = 0u32;
        let mut base = 0usize;
        for (i, &count) in self.counts.iter().enumerate() {
            let end = base + usize::from(count);
            if let Some(k) = self.symbols[base..end].iter().position(|&s| s == symbol) {
                return Ok(((first + k as u32) as u16, (i + 1) as u8));
            }
            first = (first + u32::from(count)) << 1;
            base = end;
        }
        Err(Error::Coefficient)
    }
}

// One extra all-ones code point must remain free at every depth.
// Callers grow this tree at most 16 times.
pub(crate) const fn next_level(remaining: u32, count: u8) -> Option<u32> {
    let doubled = remaining * 2;
    if count as u32 >= doubled {
        None
    } else {
        Some(doubled - count as u32)
    }
}

/// Scale one quantization value using the IJG quality convention.
/// Quality must be 1 through 100. Example tables are at quality 50.
/// linux: exynos/smfc/smfc-regs.c, quantization table generation.
#[inline]
pub const fn scaled(base: u8, quality: u8) -> Result<u8> {
    if quality == 0 || quality > 100 || base == 0 {
        return Err(Error::Table);
    }
    let q = quality as u32;
    let factor = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let value = (base as u32 * factor + 50) / 100;
    Ok(if value == 0 {
        1
    } else if value > 255 {
        255
    } else {
        value as u8
    })
}

/// Caller-owned baseline coding tables. Distinct slots can be selected
/// independently for each active component.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Tables {
    /// Zigzag-ordered 8-bit quantizers.
    pub quant: [Option<[u8; 64]>; 4],
    /// DC difference categories.
    pub dc: [Option<Huffman<12>>; 2],
    /// AC run and magnitude symbols.
    pub ac: [Option<Huffman<162>>; 2],
}

impl Tables {
    /// Empty store. Missing selectors fail validation.
    #[inline]
    pub const fn new() -> Self {
        Self {
            quant: [None; 4],
            dc: [None; 2],
            ac: [None; 2],
        }
    }

    /// Standard example Huffman codes with quality-scaled quantizers.
    pub fn quality(quality: u8) -> Result<Self> {
        let mut t = Self::new();
        for i in 0..2 {
            let mut q = QUANT[i];
            for k in &mut q {
                *k = scaled(*k, quality)?;
            }
            t.quant[i] = Some(q);
            t.dc[i] = Some(DC[i]);
            t.ac[i] = Some(AC[i]);
        }
        Ok(t)
    }

    /// Resolve an 8-bit quantization slot.
    #[inline]
    pub fn quantizer(&self, c: &Component) -> Result<&[u8; 64]> {
        self.quant
            .get(usize::from(c.quant))
            .and_then(Option::as_ref)
            .ok_or(Error::Table)
    }
    /// Resolve a DC slot.
    #[inline]
    pub fn dc(&self, c: &Component) -> Result<&Huffman<12>> {
        self.dc
            .get(usize::from(c.dc))
            .and_then(Option::as_ref)
            .ok_or(Error::Table)
    }
    /// Resolve an AC slot.
    #[inline]
    pub fn ac(&self, c: &Component) -> Result<&Huffman<162>> {
        self.ac
            .get(usize::from(c.ac))
            .and_then(Option::as_ref)
            .ok_or(Error::Table)
    }
}
