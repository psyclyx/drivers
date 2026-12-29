//! The command processor's microcode (`gen80200_sqe.fw`): raw little-endian
//! words, of which the first is a header that stays behind
//! (`adreno_get_firmware()`).
use crate::{Invalid, Result};

/// A checked image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Microcode<'a> {
    body: &'a [u8],
    version: u32,
}

/// What saving a context takes, in KiB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record {
    /// All of it.
    pub total: u32,
    /// The part of the ray tracing processor.
    pub aqe: u32,
    /// `total` has on-chip memory in it.
    pub whole: bool,
}

impl<'a> Microcode<'a> {
    /// Accept a file. Every microcode of this generation has what the driver
    /// uses, so only its shape is checked.
    ///
    /// The contents are not authenticated: this path has no signature.
    pub fn parse(file: &'a [u8]) -> Result<Self> {
        let word = |i: usize| {
            let b = file.get(i * 4..i * 4 + 4)?;
            Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        let (Some(first), Some(patch), true) = (word(1), word(3), file.len().is_multiple_of(4))
        else {
            return Err(Invalid::Image.into());
        };
        // A patched image keeps its old number behind a nibble of 0xa and
        // its patch level elsewhere.
        let version = if first & 0xf == 0xa {
            first & !0xfff | (patch & 0xff_f000) >> 12
        } else {
            first
        };
        Ok(Self {
            body: &file[4..],
            version,
        })
    }

    /// What the GPU is given.
    #[must_use]
    pub const fn body(&self) -> &'a [u8] {
        self.body
    }

    /// What a context record takes on the chip with this revision
    /// (`adreno_populate_ctxt_record_size()`). `None` if the image does not
    /// say.
    #[must_use]
    pub(crate) fn record(&self, revision: u32) -> Option<Record> {
        // Values hide in the lower part of instructions.
        const VALUE: u32 = 0xff_ffff;
        let word = |i: usize| {
            let b = self.body.get(i.checked_mul(4)?..)?.first_chunk::<4>()?;
            Some(u32::from_le_bytes(*b))
        };
        if word(5)? & VALUE != 0xa_dded {
            return None;
        }
        let table = (word(6)? & VALUE) as usize;
        let (version, shape) = (word(table)?, word(table + 1)?);
        let (stride, count) = ((shape & 0xffff) as usize, (shape >> 16) as usize);
        let wanted = (revision >> 24 << 12) | revision >> 16 & 0xff;
        (0..count)
            .map_while(|i| {
                let at = table + 4 + i * stride;
                Some((word(at)?, word(at + 1)?, word(at + 2)?))
            })
            .find(|(chip, ..)| chip >> 16 == wanted)
            // More would not fit in what the GMU is told.
            .filter(|(_, total, aqe)| total | aqe <= 1 << 20)
            .map(|(_, total, aqe)| Record {
                total,
                aqe,
                whole: version & 0xfff < 2,
            })
    }

    /// The version as the vendor driver reports it.
    #[must_use]
    pub const fn version(&self) -> u32 {
        self.version
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    #[test]
    fn images() {
        let file =
            |words: &[u32]| -> Vec<u8> { words.iter().flat_map(|w| w.to_le_bytes()).collect() };
        for (words, version) in [
            ([9, 0x0840_0190, 1, 2], 0x0840_0190),
            ([9, 0x0840_000a, 1, 0x7000], 0x0840_0007),
        ] {
            let f = file(&words);
            let m = Microcode::parse(&f).unwrap();
            assert_eq!((m.version(), m.body()), (version, &f[4..]));
        }
        for f in [&[][..], &[0; 12], &[0; 17]] {
            assert_eq!(Microcode::parse(f), Err(Invalid::Image.into()));
        }
    }

    /// `adreno_get_ctxt_record_size()`'s table, as the microcode has it.
    #[test]
    fn the_size_of_a_record() {
        let mut words = [0u32; 28];
        words[..2].copy_from_slice(&[9, 0x0840_0190]);
        let body = &mut words[1..];
        (body[5], body[6]) = (0x120a_dded, 0x3400_0008);
        body[8..12].copy_from_slice(&[1, 2 << 16 | 4, 0, 0]);
        body[12..16].copy_from_slice(&[0x7090_0000, 5, 6, 0]);
        body[16..20].copy_from_slice(&[0x8002_0000, 19_708, 16, 0]);
        let find = |words: &[u32], revision| {
            let file: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
            Microcode::parse(&file).unwrap().record(revision)
        };
        let want = Record {
            total: 19_708,
            aqe: 16,
            whole: true,
        };
        assert_eq!(find(&words, 0x0802_0100), Some(want));
        assert_eq!(find(&words, 0x0803_0100), None);
        for (at, value) in [(6, 0), (7, 0x7f_ffff), (18, 1 << 21), (10, 0)] {
            let mut broken = words;
            broken[at] = value;
            assert_eq!(find(&broken, 0x0802_0100), None, "{at}");
        }
        assert_eq!(find(&words[..18], 0x0802_0100), None);
    }
}
