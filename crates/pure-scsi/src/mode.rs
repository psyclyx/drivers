//! MODE SENSE (6)/(10) parameter headers (SPC-4 7.5.5, 7.5.6) and the
//! Caching mode page (SBC-3 6.4.5), the fields `sd_read_write_protect_flag`
//! and `sd_read_cache_type` read.

use pure_hw::ByteSource;

/// The mode parameter header, either form.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ModeHeader {
    /// MODE DATA LENGTH: bytes after this field.
    pub data_length: u16,
    /// MEDIUM TYPE.
    pub medium_type: u8,
    /// DEVICE-SPECIFIC PARAMETER; bit 7 is WP for block devices.
    pub device_specific: u8,
    /// BLOCK DESCRIPTOR LENGTH.
    pub block_descriptor_length: u16,
    /// Length of this header: 4 or 8.
    pub header_len: u8,
}

impl ModeHeader {
    /// Decode a MODE SENSE (6) header (4 bytes).
    #[must_use]
    pub fn parse6<B: ByteSource + ?Sized>(buf: &B) -> Option<Self> {
        if buf.len() < 4 {
            return None;
        }
        Some(Self {
            data_length: u16::from(buf.u8_at(0)),
            medium_type: buf.u8_at(1),
            device_specific: buf.u8_at(2),
            block_descriptor_length: u16::from(buf.u8_at(3)),
            header_len: 4,
        })
    }
    /// Decode a MODE SENSE (10) header (8 bytes).
    #[must_use]
    pub fn parse10<B: ByteSource + ?Sized>(buf: &B) -> Option<Self> {
        if buf.len() < 8 {
            return None;
        }
        Some(Self {
            data_length: u16::from_be_bytes(buf.array_at(0)),
            medium_type: buf.u8_at(2),
            device_specific: buf.u8_at(3),
            block_descriptor_length: u16::from_be_bytes(buf.array_at(6)),
            header_len: 8,
        })
    }
    /// Encode a (6) header (`data_length` and the block descriptor length
    /// truncated to a byte).
    #[must_use]
    pub fn to_bytes6(&self) -> [u8; 4] {
        [
            self.data_length as u8,
            self.medium_type,
            self.device_specific,
            self.block_descriptor_length as u8,
        ]
    }
    /// Encode a (10) header.
    #[must_use]
    pub fn to_bytes10(&self) -> [u8; 8] {
        let l = self.data_length.to_be_bytes();
        let b = self.block_descriptor_length.to_be_bytes();
        [
            l[0],
            l[1],
            self.medium_type,
            self.device_specific,
            0,
            0,
            b[0],
            b[1],
        ]
    }
    /// The write-protect bit (`sd_read_write_protect_flag`: `data.device_specific & 0x80`).
    #[inline]
    #[must_use]
    pub const fn write_protected(&self) -> bool {
        self.device_specific & 0x80 != 0
    }
    /// Offset of the first mode page: header plus block descriptors.
    #[inline]
    #[must_use]
    pub const fn pages_offset(&self) -> usize {
        self.header_len as usize + self.block_descriptor_length as usize
    }
}

/// Caching mode page (page code 0x08), the bits `sd_read_cache_type`
/// reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CachingPage {
    /// WCE: write cache enable (byte 2 bit 2).
    pub write_cache_enabled: bool,
    /// RCD: read cache disable (byte 2 bit 0).
    pub read_cache_disabled: bool,
    /// DPOFUA from the header's device-specific parameter (bit 4), whether
    /// FUA is honoured; `sd` reads it from `data.device_specific & 0x10`.
    pub dpofua: bool,
}

impl CachingPage {
    /// Page code.
    pub const CODE: u8 = 0x08;
    /// Length of a full Caching page (bytes after the 2-byte page header),
    /// as `sd_read_cache_type` requests (`len = 20`).
    pub const LEN: u8 = 0x12;

    /// Find and decode the Caching page after `header` in `buf`, walking
    /// the page list as `sd_read_cache_type` does (page code in bits 5:0,
    /// SPF subpage headers skipped by their 4-byte form).
    #[must_use]
    pub fn find<B: ByteSource + ?Sized>(buf: &B, header: &ModeHeader) -> Option<Self> {
        let end = buf
            .len()
            .min(usize::from(header.data_length) + if header.header_len == 4 { 1 } else { 2 });
        let mut off = header.pages_offset();
        while off + 2 <= end {
            let b0 = buf.u8_at(off);
            let spf = b0 & 0x40 != 0;
            let page = b0 & 0x3f;
            let len = if spf {
                if off + 4 > end {
                    return None;
                }
                usize::from(u16::from_be_bytes([buf.u8_at(off + 2), buf.u8_at(off + 3)])) + 4
            } else {
                usize::from(buf.u8_at(off + 1)) + 2
            };
            if page == Self::CODE && !spf {
                if off + 3 > end {
                    return None;
                }
                let b2 = buf.u8_at(off + 2);
                return Some(Self {
                    write_cache_enabled: b2 & 0x04 != 0,
                    read_cache_disabled: b2 & 0x01 != 0,
                    dpofua: header.device_specific & 0x10 != 0,
                });
            }
            if len == 0 {
                return None;
            }
            off += len;
        }
        None
    }

    /// Encode a 20-byte Caching page (a model's reply).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 20] {
        let mut b = [0u8; 20];
        b[0] = Self::CODE;
        b[1] = Self::LEN;
        b[2] = ((self.write_cache_enabled as u8) << 2) | self.read_cache_disabled as u8;
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn header_roundtrip(len: u16, mt: u8, ds: u8, bdl: u16) {
            let h = ModeHeader { data_length: len, medium_type: mt, device_specific: ds, block_descriptor_length: bdl, header_len: 8 };
            prop_assert_eq!(ModeHeader::parse10(&h.to_bytes10()), Some(h));
            let h6 = ModeHeader { data_length: u16::from(len as u8), block_descriptor_length: u16::from(bdl as u8), header_len: 4, ..h };
            prop_assert_eq!(ModeHeader::parse6(&h6.to_bytes6()), Some(h6));
            prop_assert_eq!(h.write_protected(), ds & 0x80 != 0);
        }

        #[test]
        fn caching_page_found_after_other_pages(wce: bool, rcd: bool, dpofua: bool, filler in prop::collection::vec(0u8..40, 0..3)) {
            let mut body: Vec<u8> = Vec::new();
            for (i, f) in filler.iter().enumerate() {
                // Other pages: code 1..=7 with f bytes of payload.
                body.push(1 + i as u8);
                body.push(*f);
                body.extend(core::iter::repeat_n(0xaa, *f as usize));
            }
            let page = CachingPage { write_cache_enabled: wce, read_cache_disabled: rcd, dpofua };
            body.extend_from_slice(&page.to_bytes());
            let hdr = ModeHeader { data_length: (body.len() + 6) as u16, medium_type: 0, device_specific: if dpofua { 0x10 } else { 0 }, block_descriptor_length: 0, header_len: 8 };
            let mut buf = hdr.to_bytes10().to_vec();
            buf.extend(body);
            prop_assert_eq!(CachingPage::find(&buf[..], &hdr), Some(page));
        }
    }

    #[test]
    fn missing_page() {
        let hdr = ModeHeader {
            data_length: 3,
            medium_type: 0,
            device_specific: 0,
            block_descriptor_length: 0,
            header_len: 4,
        };
        let buf = [3u8, 0, 0, 0, 0x01, 0x00];
        assert_eq!(CachingPage::find(&buf, &hdr), None);
        assert_eq!(ModeHeader::parse6(&[0u8; 3]), None);
    }
}
