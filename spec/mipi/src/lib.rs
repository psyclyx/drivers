//! MIPI DSI and CSI-2 packet integrity primitives.
//!
//! ## Layers
//!
//! The six parity checks protect a 24-bit DSI packet header, or a
//! CSI-2 D-PHY header with two additional channel bits. The same
//! reflected CRC-16 covers both protocols' payloads and a CSI-2 C-PHY
//! header copy. See CSI-2 v3.0 sections 9.5 and 9.6 and Linux
//! `sun6i_dsi_ecc_compute`.
//!
//! ## Who owns what
//!
//! The caller supplies little-endian packet words and lends byte
//! slices. There are no hardware effects, addresses or allocations.
//!
//! ## Lifecycle
//!
//! Check the header before trusting its word count. Begin a fresh
//! [Crc] for every payload or C-PHY header.
//!
//! ## Wiring it into a kernel
//!
//! DSI and CSI-2 keep their own data identifiers and packet layouts.
//! Use [ecc24] for the former, [ecc26] and [repair26] for the latter.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(kani)]
mod proofs;

/// Diagnostic name.
pub const DEVICE: &str = "mipi";

/// Reflected CRC-16-CCITT with an all-ones initial state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crc(u16);

impl Crc {
    /// Start a new payload or C-PHY header.
    pub const INITIAL: Self = Self(0xffff);

    /// Advance by one byte, least significant bit first.
    #[must_use]
    #[inline]
    pub const fn byte(self, value: u8) -> Self {
        Self(hw::crc16::byte(self.0, value))
    }

    /// Append bytes in transmission order, before lane distribution.
    #[must_use]
    #[inline]
    pub fn extend(self, bytes: &[u8]) -> Self {
        Self(hw::crc16::extend(self.0, bytes))
    }

    /// No final inversion. The low byte goes on the wire first.
    #[must_use]
    #[inline]
    pub const fn value(self) -> u16 {
        self.0
    }
}

/// Compute a whole packet checksum.
#[must_use]
#[inline]
pub fn crc(bytes: &[u8]) -> u16 {
    Crc::INITIAL.extend(bytes).value()
}

struct Code {
    masks: [u32; 6],
    positions: [u8; 64],
}
const fn code() -> Code {
    // Odd-weight syndromes uniquely locate a single error. Associate
    // the six unit vectors with the parity positions. Data bits take
    // the remaining vectors in order of weight, then numeric value.
    let mut result = Code {
        masks: [0; 6],
        positions: [255; 64],
    };
    let mut bit = 0;
    while bit < 6 {
        result.positions[1 << bit] = 24 + bit;
        bit += 1;
    }
    let mut weight = 3;
    let mut pos = 0;
    while weight <= 5 {
        let mut column = 1usize;
        while column < 64 {
            if column.count_ones() == weight {
                if pos == 24 {
                    pos = 30;
                }
                result.positions[column] = pos;
                let mut row = 0;
                while row < 6 {
                    if column & (1 << row) != 0 {
                        result.masks[row] |= 1 << pos;
                    }
                    row += 1;
                }
                pos += 1;
            }
            column += 1;
        }
        weight += 2;
    }
    result
}
const CODE: Code = code();

/// Six DSI header parity bits over the low 24 bits. Any previous
/// parity field or other upper byte is ignored.
#[must_use]
#[inline]
pub const fn ecc24(header: u32) -> u8 {
    ecc26(header & 0x00ff_ffff)
}

/// Six D-PHY header parity bits for a little-endian 32-bit wire header.
/// Bits 31 and 30 carry the extended channel. Bits 29 through 24 are
/// parity positions and are ignored in the input.
#[must_use]
#[inline]
pub const fn ecc26(header: u32) -> u8 {
    let mut p = 0;
    let mut bit = 0;
    while bit < 6 {
        p |= (((CODE.masks[bit] & header).count_ones() & 1) as u8) << bit;
        bit += 1;
    }
    p
}

/// Recover a D-PHY packet header with one bit error. Return the
/// corrected wire word and any corrected bit, numbering bit zero at
/// the low bit of the Data Identifier. Two corrupt bits produce an
/// error containing the nonzero syndrome. Damage beyond that distance
/// may be indistinguishable from a valid word or a single-bit error.
#[inline]
pub fn repair26(raw: u32) -> Result<(u32, Option<u8>), u8> {
    let syndrome = ecc26(raw) ^ ((raw >> 24) as u8 & 63);
    if syndrome == 0 {
        return Ok((raw, None));
    }
    let bit = CODE.positions[usize::from(syndrome)];
    if bit == 255 {
        return Err(syndrome);
    }
    Ok((raw ^ (1 << bit), Some(bit)))
}
