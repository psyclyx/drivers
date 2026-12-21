//! Image data types, Bayer order and exact packed rows. The CPU codecs
//! follow Linux `pixfmt-srggb10p`, `pixfmt-srggb12p`, `pixfmt-srggb14p`
//! and `pixfmt-srggb16`, including little-endian storage for 16-bit data.
//! The wire codecs follow CSI-2 v3.0 §11, including high-byte-first
//! RAW16 and high-half-first RAW20 and RAW24.

use crate::DataType;

/// CSI-2 raw sample precision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Raw {
    /// Six bits.
    Bits6 = 6,
    /// Seven bits.
    Bits7 = 7,
    /// Eight bits.
    Bits8 = 8,
    /// Ten bits.
    Bits10 = 10,
    /// Twelve bits.
    Bits12 = 12,
    /// Fourteen bits.
    Bits14 = 14,
    /// Sixteen bits.
    Bits16 = 16,
    /// Twenty bits.
    Bits20 = 20,
    /// Twenty-four bits.
    Bits24 = 24,
    /// Twenty-eight bits.
    Bits28 = 28,
}

/// Packing and conversion failures. No partial row is committed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PackingError {
    /// The selected precision has no codec for this sample type.
    Unsupported,
    /// Pixel or byte count differs from a whole number of packed groups.
    Length,
    /// An input sample does not fit in the selected precision.
    Sample(u16),
    /// An input sample is too large for the selected wide format.
    Wide(u32),
}

impl Raw {
    /// Data-type field.
    #[must_use]
    pub const fn dt(self) -> DataType {
        DataType::from_raw(self)
    }
    /// Bits per sample.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self as u8
    }
    /// Samples and bytes in the smallest whole packed group.
    #[must_use]
    pub const fn group(self) -> (u8, u8) {
        match self {
            Self::Bits6 => (4, 3),
            Self::Bits7 => (8, 7),
            Self::Bits8 => (1, 1),
            Self::Bits10 => (4, 5),
            Self::Bits12 => (2, 3),
            Self::Bits14 => (4, 7),
            Self::Bits16 => (1, 2),
            Self::Bits20 => (2, 5),
            Self::Bits24 => (1, 3),
            Self::Bits28 => (2, 7),
        }
    }
    /// Number of packed bytes in a nonempty row. Reject partial groups.
    #[must_use]
    pub const fn row_bytes(self, samples: u32) -> Option<u32> {
        let (n, b) = self.group();
        if samples == 0 || !samples.is_multiple_of(n as u32) {
            return None;
        }
        (samples / n as u32).checked_mul(b as u32)
    }
    /// Word count when a single long packet carries the entire row.
    #[must_use]
    pub fn word_count(self, samples: u32) -> Option<u16> {
        u16::try_from(self.row_bytes(samples)?).ok()
    }
    /// Whole pixels in a nonempty long packet, or no value for a
    /// fractional group. A pixel count may exceed the u16 word count.
    #[must_use]
    pub const fn pixels(self, bytes: u16) -> Option<u32> {
        let (n, b) = self.group();
        if bytes == 0 || !bytes.is_multiple_of(b as u16) {
            return None;
        }
        Some(bytes as u32 / b as u32 * n as u32)
    }
    fn validate(self, samples: usize, len: usize) -> Result<(usize, usize), PackingError> {
        let (size, bytes) = self.group();
        let n = usize::from(size);
        let b = usize::from(bytes);
        if samples == 0 || !samples.is_multiple_of(n) || (samples / n).checked_mul(b) != Some(len) {
            return Err(PackingError::Length);
        }
        Ok((n, b))
    }

    /// Encode a CPU row. RAW16 uses little-endian samples. RAW6 and RAW7
    /// are contiguous, LSB first. For 10, 12 and 14 bits the highest eight
    /// bits of all samples come first, followed by the remaining bits
    /// in sample order, starting at bit zero.
    #[inline]
    pub fn pack(self, samples: &[u16], out: &mut [u8]) -> Result<(), PackingError> {
        if self.bits() > 16 {
            return Err(PackingError::Unsupported);
        }
        let (n, b) = self.validate(samples.len(), out.len())?;
        let limit = 1u32 << self.bits();
        if let Some(&s) = samples.iter().find(|&&s| u32::from(s) >= limit) {
            return Err(PackingError::Sample(s));
        }
        if self.bits() < 8 {
            for (group, bytes) in samples.chunks_exact(n).zip(out.chunks_exact_mut(b)) {
                let stream = group
                    .iter()
                    .rev()
                    .fold(0u64, |prev, &v| prev << self.bits() | u64::from(v));
                bytes.copy_from_slice(&stream.to_le_bytes()[..b]);
            }
            return Ok(());
        }
        if self == Self::Bits16 {
            for (&sample, word) in samples.iter().zip(out.as_chunks_mut::<2>().0) {
                word.copy_from_slice(&sample.to_le_bytes());
            }
            return Ok(());
        }
        let tail = self.bits() - 8;
        let mask = (1u32 << tail) - 1;
        for (group, bytes) in samples.chunks_exact(n).zip(out.chunks_exact_mut(b)) {
            let mut lo = 0u32;
            for (i, &value) in group.iter().enumerate() {
                bytes[i] = (value >> tail) as u8;
                lo |= (u32::from(value) & mask) << (i * usize::from(tail));
            }
            bytes[n..].copy_from_slice(&lo.to_le_bytes()[..b - n]);
        }
        Ok(())
    }

    /// Decode one complete CPU row into right-aligned samples.
    #[inline]
    pub fn unpack(self, bytes: &[u8], samples: &mut [u16]) -> Result<(), PackingError> {
        if self.bits() > 16 {
            return Err(PackingError::Unsupported);
        }
        let (n, b) = self.validate(samples.len(), bytes.len())?;
        if self.bits() < 8 {
            for (group, data) in samples.chunks_exact_mut(n).zip(bytes.chunks_exact(b)) {
                let mut stream = data
                    .iter()
                    .rev()
                    .fold(0u64, |prev, &v| prev << 8 | u64::from(v));
                for sample in group {
                    *sample = stream as u16 & ((1 << self.bits()) - 1);
                    stream >>= self.bits();
                }
            }
            return Ok(());
        }
        if self == Self::Bits16 {
            for (sample, word) in samples.iter_mut().zip(bytes.as_chunks::<2>().0) {
                *sample = u16::from_le_bytes(*word);
            }
            return Ok(());
        }
        let tail = self.bits() - 8;
        let mask = (1u32 << tail) - 1;
        for (group, data) in samples.chunks_exact_mut(n).zip(bytes.chunks_exact(b)) {
            let mut low = [0; 4];
            low[..b - n].copy_from_slice(&data[n..]);
            let mut lo = u32::from_le_bytes(low);
            for (i, sample) in group.iter_mut().enumerate() {
                *sample = (u16::from(data[i]) << tail) | ((lo & mask) as u16);
                lo >>= tail;
            }
        }
        Ok(())
    }

    /// Encode a complete CSI-2 payload row for RAW6 through RAW16.
    /// On the wire RAW16 sends the most significant byte first.
    #[inline]
    pub fn pack_wire(self, samples: &[u16], bytes: &mut [u8]) -> Result<(), PackingError> {
        if self != Self::Bits16 {
            return self.pack(samples, bytes);
        }
        self.validate(samples.len(), bytes.len())?;
        for (&value, dst) in samples.iter().zip(bytes.as_chunks_mut::<2>().0) {
            *dst = value.to_be_bytes();
        }
        Ok(())
    }

    /// Decode a complete packet row from the CSI-2 wire encoding.
    #[inline]
    pub fn unpack_wire(self, bytes: &[u8], samples: &mut [u16]) -> Result<(), PackingError> {
        if self != Self::Bits16 {
            return self.unpack(bytes, samples);
        }
        self.validate(samples.len(), bytes.len())?;
        for (value, src) in samples.iter_mut().zip(bytes.as_chunks::<2>().0) {
            *value = u16::from_be_bytes(*src);
        }
        Ok(())
    }

    const fn half(self) -> Result<Self, PackingError> {
        match self {
            Self::Bits20 => Ok(Self::Bits10),
            Self::Bits24 => Ok(Self::Bits12),
            _ => Err(PackingError::Unsupported),
        }
    }

    /// Encode RAW20 or RAW24. Each sample occupies two consecutive
    /// half-width positions in a standard RAW10 or RAW12 group.
    #[inline]
    pub fn pack_wide(self, samples: &[u32], bytes: &mut [u8]) -> Result<(), PackingError> {
        let half = self.half()?;
        let (n, b) = self.validate(samples.len(), bytes.len())?;
        if let Some(&bad) = samples.iter().find(|&&v| v >= 1 << self.bits()) {
            return Err(PackingError::Wide(bad));
        }
        let mask = (1 << half.bits()) - 1;
        for (group, dst) in samples.chunks_exact(n).zip(bytes.chunks_exact_mut(b)) {
            let mut fields = [0; 4];
            for (pair, &v) in fields.as_chunks_mut::<2>().0.iter_mut().zip(group) {
                *pair = [(v >> half.bits()) as u16, (v & mask) as u16];
            }
            half.pack(&fields[..n * 2], dst)?;
        }
        Ok(())
    }

    /// Decode RAW20 or RAW24 into right-aligned 32-bit samples.
    #[inline]
    pub fn unpack_wide(self, bytes: &[u8], samples: &mut [u32]) -> Result<(), PackingError> {
        let half = self.half()?;
        let (n, b) = self.validate(samples.len(), bytes.len())?;
        for (group, src) in samples.chunks_exact_mut(n).zip(bytes.chunks_exact(b)) {
            let mut fields = [0; 4];
            half.unpack(src, &mut fields[..n * 2])?;
            for (pair, value) in fields.as_chunks::<2>().0.iter().zip(group) {
                *value = u32::from(pair[0]) << half.bits() | u32::from(pair[1]);
            }
        }
        Ok(())
    }
}

/// First two rows and columns of the repeating color filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Bayer {
    /// Red, green, green, blue.
    Rggb = 0,
    /// Green, red, blue, green.
    Grbg = 1,
    /// Green, blue, red, green.
    Gbrg = 2,
    /// Blue, green, green, red.
    Bggr = 3,
}
impl Bayer {
    /// Effective mosaic after removing columns at the left and rows at
    /// the top. Odd offsets flip the corresponding phase bit.
    #[must_use]
    pub const fn crop(self, left: u32, top: u32) -> Self {
        let x = (left & 1) as u8;
        let y = ((top & 1) << 1) as u8;
        match self as u8 ^ x ^ y {
            0 => Self::Rggb,
            1 => Self::Grbg,
            2 => Self::Gbrg,
            _ => Self::Bggr,
        }
    }
}
