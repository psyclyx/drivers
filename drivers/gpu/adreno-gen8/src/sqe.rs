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
}
