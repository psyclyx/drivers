//! The microcode image (`a630_sqe.fw`): raw little-endian words, of which
//! the first is a header that stays behind (`adreno_fw_create_bo()`).
use crate::{Invalid, Result, Unsupported};

/// The first version with `CP_WHERE_AM_I` built in.
const WHERE_AM_I: u32 = 0x190;

/// A checked image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Microcode<'a> {
    body: &'a [u8],
    version: u32,
}

impl<'a> Microcode<'a> {
    /// Accept a file whose microcode can report the ring's read pointer.
    /// Without that the ring never drains, because the GPU has no other
    /// way to say it (`a6xx_ucode_check_version()`).
    ///
    /// The contents are not authenticated: this path has no signature.
    pub fn parse(file: &'a [u8]) -> Result<Self> {
        let word = |i: usize| {
            let b = file.get(i * 4..i * 4 + 4)?;
            Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        if !file.len().is_multiple_of(4) {
            return Err(Invalid::Image.into());
        }
        let (Some(first), Some(patch)) = (word(1), word(3)) else {
            return Err(Invalid::Image.into());
        };
        // A patched image keeps its old number behind a nibble of 0xa and
        // its patch level elsewhere.
        let patched = first & 0xf == 0xa;
        let version = if patched {
            first & !0xfff | (patch & 0xff_f000) >> 12
        } else {
            first
        };
        if (patched && patch & 0xf >= 1) || first & 0xfff >= WHERE_AM_I {
            Ok(Self {
                body: &file[4..],
                version,
            })
        } else {
            Err(Unsupported::Microcode { version }.into())
        }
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
    use crate::Error;
    extern crate std;
    use std::vec::Vec;

    fn file(words: &[u32]) -> Vec<u8> {
        words.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    #[test]
    fn versions() {
        let f = file(&[0xdead, 0x016e_e190, 1, 2, 3]);
        let m = Microcode::parse(&f).unwrap();
        assert_eq!((m.version(), m.body()), (0x016e_e190, &f[4..]));
        // Too old, then patched, then patched without the fix.
        for (words, ok) in [
            ([0, 0x016e_e18f, 0, 0], false),
            ([0, 0x016e_e08a, 0, 1], true),
            ([0, 0x016e_e08a, 0, 0], false),
        ] {
            let f = file(&words);
            let r = Microcode::parse(&f);
            assert_eq!(r.is_ok(), ok);
            assert!(ok || matches!(r, Err(Error::Unsupported(Unsupported::Microcode { .. }))));
        }
    }

    #[test]
    fn short_or_odd_files() {
        for f in [&[][..], &[0; 12], &[0; 17]] {
            assert_eq!(Microcode::parse(f), Err(Invalid::Image.into()));
        }
    }
}
