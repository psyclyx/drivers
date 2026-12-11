//! String descriptors (USB 2.0 9.6.7): the language table at index 0 and
//! UTF-16LE strings elsewhere, with the fix-ups `usb_string_sub` applies.

use pure_hw::ByteSource;

use super::ch9::descriptor;

/// A string descriptor as read from the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StringDescriptor<'a> {
    bytes: &'a [u8],
}

impl<'a> StringDescriptor<'a> {
    /// Default language when the device has no table (`usb_get_langid`:
    /// "defaulting to English").
    pub const LANGID_ENGLISH_US: u16 = 0x0409;

    /// Wrap `bytes` as `usb_string_sub` would see them after a read of
    /// `rc` bytes: the length is `min(bLength, rc)` forced even, and the
    /// result must be at least 2 bytes. `None` for anything shorter.
    /// A type byte other than STRING is tolerated (Linux only logs it).
    #[must_use]
    pub fn new(bytes: &'a [u8]) -> Option<Self> {
        if bytes.len() < 2 {
            return None;
        }
        let mut rc = bytes.len();
        if usize::from(bytes[0]) < rc {
            rc = usize::from(bytes[0]);
        }
        rc -= rc & 1;
        if rc < 2 {
            return None;
        }
        Some(Self {
            bytes: &bytes[..rc],
        })
    }

    /// The bytes after the 2-byte header.
    #[inline]
    #[must_use]
    pub fn payload(&self) -> &'a [u8] {
        &self.bytes[2..]
    }

    /// The UTF-16LE code units.
    pub fn utf16_units(&self) -> impl Iterator<Item = u16> + 'a {
        self.payload()
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_le_bytes(*c))
    }

    /// The language ids of a descriptor 0 (`usb_get_langid` uses the
    /// first).
    pub fn lang_ids(&self) -> impl Iterator<Item = u16> + 'a {
        self.utf16_units()
    }

    /// The first language id, or English when the table is empty or
    /// malformed (`usb_get_langid`: "`err > 0 && err < 4`" → 0x0409).
    #[must_use]
    pub fn default_lang_id(&self) -> u16 {
        self.lang_ids().next().unwrap_or(Self::LANGID_ENGLISH_US)
    }

    /// Copy the characters into `out` as UTF-8, returning how many bytes
    /// were written (`utf16s_to_utf8s`); stops at the first character that
    /// does not fit. Surrogate pairs are combined; unpaired surrogates
    /// become U+FFFD.
    pub fn copy_utf8(&self, out: &mut [u8]) -> usize {
        let mut n = 0;
        let mut units = self.utf16_units().peekable();
        while let Some(u) = units.next() {
            let c = match u {
                0xd800..=0xdbff => match units.peek() {
                    Some(&lo @ 0xdc00..=0xdfff) => {
                        units.next();
                        let cp =
                            0x1_0000 + ((u32::from(u) - 0xd800) << 10) + (u32::from(lo) - 0xdc00);
                        char::from_u32(cp).unwrap_or('\u{fffd}')
                    }
                    _ => '\u{fffd}',
                },
                0xdc00..=0xdfff => '\u{fffd}',
                u => char::from_u32(u32::from(u)).unwrap_or('\u{fffd}'),
            };
            let len = c.len_utf8();
            if n + len > out.len() {
                break;
            }
            c.encode_utf8(&mut out[n..n + len]);
            n += len;
        }
        n
    }

    /// Copy ASCII characters into `out`, stopping at the first non-ASCII
    /// unit or when `out` is full; returns the count. What
    /// `usbnet_get_ethernet_addr` needs for the 12 hex digits of
    /// `iMACAddress`.
    pub fn copy_ascii(&self, out: &mut [u8]) -> usize {
        let mut n = 0;
        for u in self.utf16_units() {
            if u >= 0x80 || n >= out.len() {
                break;
            }
            out[n] = u as u8;
            n += 1;
        }
        n
    }

    /// Encode a string descriptor from ASCII/UTF-8 text into `out`
    /// (a model's job); returns the descriptor length written, at most
    /// 255 bytes.
    pub fn encode(text: &str, out: &mut [u8]) -> usize {
        let mut n = 2;
        for u in text.encode_utf16() {
            if n + 2 > out.len().min(255) {
                break;
            }
            out[n..n + 2].copy_from_slice(&u.to_le_bytes());
            n += 2;
        }
        if out.len() >= 2 {
            out[0] = n as u8;
            out[1] = descriptor::STRING;
        }
        n
    }

    /// The language-id descriptor 0 for a single language.
    #[must_use]
    pub const fn lang_table(lang_id: u16) -> [u8; 4] {
        let l = lang_id.to_le_bytes();
        [4, descriptor::STRING, l[0], l[1]]
    }
}

/// Read a string descriptor out of a DMA buffer the device filled, as
/// `usb_string_sub` interprets a read of `rc` bytes. Copies at most
/// `out.len()` bytes and returns the trimmed length, or `None` if fewer
/// than 2 bytes are usable.
#[must_use]
pub fn copy_descriptor<B: ByteSource + ?Sized>(
    src: &B,
    rc: usize,
    out: &mut [u8],
) -> Option<usize> {
    let rc = rc.min(src.len()).min(out.len());
    if rc < 2 {
        return None;
    }
    let mut n = rc;
    let blen = usize::from(src.u8_at(0));
    if blen < n {
        n = blen;
    }
    n -= n & 1;
    if n < 2 {
        return None;
    }
    src.read_into(0, &mut out[..n]);
    Some(n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::string::String;
    use std::vec::Vec;

    #[test]
    fn langs_and_text() {
        let t = StringDescriptor::lang_table(0x0409);
        let d = StringDescriptor::new(&t).unwrap();
        assert_eq!(d.default_lang_id(), 0x0409);
        let empty = StringDescriptor::new(&[2u8, 3]).unwrap();
        assert_eq!(empty.default_lang_id(), 0x0409);
        let mut buf = [0u8; 64];
        let n = StringDescriptor::encode("52:54:00", &mut buf);
        assert_eq!(n, 2 + 16);
        let d = StringDescriptor::new(&buf[..n]).unwrap();
        let mut out = [0u8; 16];
        assert_eq!(d.copy_ascii(&mut out), 8);
        assert_eq!(&out[..8], b"52:54:00");
        // Odd trailing byte and a bLength longer than the read are trimmed.
        let odd = [9u8, 3, b'a', 0, b'b', 0, b'c'];
        let d = StringDescriptor::new(&odd).unwrap();
        assert_eq!(d.payload().len(), 4);
        assert_eq!(StringDescriptor::new(&[1u8]), None);
        assert_eq!(StringDescriptor::new(&[1u8, 3, 0]), None);
        // DMA copy obeys the same rules.
        let mut out = [0u8; 8];
        assert_eq!(copy_descriptor(&odd, 7, &mut out), Some(6));
        assert_eq!(copy_descriptor(&odd, 1, &mut out), None);
    }

    proptest! {
        #[test]
        fn utf8_roundtrip(s in "[a-zA-Z0-9 \\-_:.\\u{80}-\\u{7ff}\\u{10000}-\\u{10fff}]{0,30}") {
            let mut buf = [0u8; 255];
            let n = StringDescriptor::encode(&s, &mut buf);
            let d = StringDescriptor::new(&buf[..n]).unwrap();
            let mut out = [0u8; 512];
            let m = d.copy_utf8(&mut out);
            let got = String::from_utf8(out[..m].to_vec()).unwrap();
            // The encoder truncates at 255 bytes; the decoded text is a prefix.
            prop_assert!(s.starts_with(&got));
            if n < 255 { prop_assert_eq!(got, s); }
        }

        #[test]
        fn never_panics(bytes in prop::collection::vec(any::<u8>(), 0..40)) {
            if let Some(d) = StringDescriptor::new(&bytes) {
                let mut out = [0u8; 8];
                let _ = d.copy_utf8(&mut out);
                let _ = d.copy_ascii(&mut out);
                let _: Vec<u16> = d.lang_ids().collect();
            }
        }
    }
}
