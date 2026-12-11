//! NCM Transfer Blocks (NCM 1.0 chapter 3; Linux `include/uapi/linux/usb/cdc.h`
//! `struct usb_cdc_ncm_nth16`/`nth32`, `ndp16`/`ndp32`, `dpe16`/`dpe32`).
//!
//! An NTB is a transfer header (NTH) followed somewhere by one or more
//! datagram pointer tables (NDP), each a header plus `(index, length)`
//! entries ending in a null entry, plus the datagrams themselves. Both
//! formats are decoded into one shape with the fields widened to `u32`;
//! [`NtbFormat`] says which layout the bytes have.
//!
//! Decoding never panics: every reader checks `offset + size <= len`
//! with checked arithmetic and returns `None` past the end.

use pure_hw::ByteSource;

/// `USB_CDC_NCM_NTH16_SIGN` ("NCMH").
pub const NTH16_SIGN: u32 = 0x484D_434E;
/// `USB_CDC_NCM_NTH32_SIGN` ("ncmh").
pub const NTH32_SIGN: u32 = 0x686D_636E;
/// `USB_CDC_NCM_NDP16_CRC_SIGN` ("NCM1").
pub const NDP16_CRC_SIGN: u32 = 0x314D_434E;
/// `USB_CDC_NCM_NDP16_NOCRC_SIGN` ("NCM0").
pub const NDP16_NOCRC_SIGN: u32 = 0x304D_434E;
/// `USB_CDC_NCM_NDP32_CRC_SIGN` ("ncm1").
pub const NDP32_CRC_SIGN: u32 = 0x316D_636E;
/// `USB_CDC_NCM_NDP32_NOCRC_SIGN` ("ncm0").
pub const NDP32_NOCRC_SIGN: u32 = 0x306D_636E;

/// `sizeof(struct usb_cdc_ncm_nth16)`.
pub const NTH16_SIZE: usize = 12;
/// `sizeof(struct usb_cdc_ncm_nth32)`.
pub const NTH32_SIZE: usize = 16;
/// `sizeof(struct usb_cdc_ncm_ndp16)` (header without entries).
pub const NDP16_SIZE: usize = 8;
/// `sizeof(struct usb_cdc_ncm_ndp32)` (header without entries).
pub const NDP32_SIZE: usize = 16;
/// `sizeof(struct usb_cdc_ncm_dpe16)`.
pub const DPE16_SIZE: usize = 4;
/// `sizeof(struct usb_cdc_ncm_dpe32)`.
pub const DPE32_SIZE: usize = 8;
/// `USB_CDC_NCM_NDP16_LENGTH_MIN`: header, one entry, the null entry.
pub const NDP16_LENGTH_MIN: u16 = 0x10;
/// `USB_CDC_NCM_NDP32_LENGTH_MIN`.
pub const NDP32_LENGTH_MIN: u16 = 0x20;
/// `USB_CDC_NCM_NDP16_INDEX_MIN`.
pub const NDP16_INDEX_MIN: u16 = 0x000C;
/// `USB_CDC_NCM_NDP32_INDEX_MIN`.
pub const NDP32_INDEX_MIN: u16 = 0x0010;
/// `ETH_HLEN`: the shortest datagram the receive path accepts.
pub const ETH_HLEN: u32 = 14;

/// Which NTB layout is in use (`USB_CDC_NCM_NTB16_FORMAT` = 0,
/// `USB_CDC_NCM_NTB32_FORMAT` = 1; Linux `ctx->is_ndp16`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum NtbFormat {
    /// 16-bit lengths and offsets.
    #[default]
    Ntb16,
    /// 32-bit lengths and offsets.
    Ntb32,
}

impl NtbFormat {
    /// `wValue` of SET_NTB_FORMAT.
    #[inline]
    #[must_use]
    pub const fn request_value(self) -> u16 {
        match self {
            Self::Ntb16 => 0,
            Self::Ntb32 => 1,
        }
    }
    /// The NTH size.
    #[inline]
    #[must_use]
    pub const fn nth_size(self) -> usize {
        match self {
            Self::Ntb16 => NTH16_SIZE,
            Self::Ntb32 => NTH32_SIZE,
        }
    }
    /// The NDP header size.
    #[inline]
    #[must_use]
    pub const fn ndp_size(self) -> usize {
        match self {
            Self::Ntb16 => NDP16_SIZE,
            Self::Ntb32 => NDP32_SIZE,
        }
    }
    /// The size of one datagram pointer entry.
    #[inline]
    #[must_use]
    pub const fn dpe_size(self) -> usize {
        match self {
            Self::Ntb16 => DPE16_SIZE,
            Self::Ntb32 => DPE32_SIZE,
        }
    }
    /// The NTH signature.
    #[inline]
    #[must_use]
    pub const fn nth_sign(self) -> u32 {
        match self {
            Self::Ntb16 => NTH16_SIGN,
            Self::Ntb32 => NTH32_SIGN,
        }
    }
    /// The no-CRC NDP signature (the only one Linux sends or accepts).
    #[inline]
    #[must_use]
    pub const fn ndp_nocrc_sign(self) -> u32 {
        match self {
            Self::Ntb16 => NDP16_NOCRC_SIGN,
            Self::Ntb32 => NDP32_NOCRC_SIGN,
        }
    }
    /// The smallest legal `wLength` of an NDP.
    #[inline]
    #[must_use]
    pub const fn ndp_length_min(self) -> u16 {
        match self {
            Self::Ntb16 => NDP16_LENGTH_MIN,
            Self::Ntb32 => NDP32_LENGTH_MIN,
        }
    }
    /// The NDP `wLength` for `entries` entries plus the null entry.
    #[inline]
    #[must_use]
    pub const fn ndp_length(self, entries: usize) -> usize {
        self.ndp_size() + (entries + 1) * self.dpe_size()
    }
    /// The largest block length the format can express.
    #[inline]
    #[must_use]
    pub const fn max_block_length(self) -> u32 {
        match self {
            Self::Ntb16 => u16::MAX as u32,
            Self::Ntb32 => u32::MAX,
        }
    }
}

/// Read `N` bytes at `offset`, or `None` if they are not all there.
#[inline]
fn bytes_at<const N: usize, B: ByteSource + ?Sized>(src: &B, offset: usize) -> Option<[u8; N]> {
    let end = offset.checked_add(N)?;
    if end > src.len() {
        return None;
    }
    Some(src.array_at::<N>(offset))
}

#[inline]
fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

#[inline]
fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// A transfer header, either format (`struct usb_cdc_ncm_nth16`/`nth32`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Nth {
    /// dwSignature.
    pub signature: u32,
    /// wHeaderLength.
    pub header_length: u16,
    /// wSequence.
    pub sequence: u16,
    /// wBlockLength / dwBlockLength.
    pub block_length: u32,
    /// wNdpIndex / dwNdpIndex: offset of the first NDP.
    pub ndp_index: u32,
}

impl Nth {
    /// A header as a host writes it: the format's signature and size.
    #[must_use]
    pub const fn new(format: NtbFormat, sequence: u16, block_length: u32, ndp_index: u32) -> Self {
        Self {
            signature: format.nth_sign(),
            header_length: format.nth_size() as u16,
            sequence,
            block_length,
            ndp_index,
        }
    }

    /// Decode the header at offset 0. `None` if `src` is shorter than the
    /// format's NTH. Fields are not validated.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(format: NtbFormat, src: &B) -> Option<Self> {
        let b: [u8; NTH32_SIZE] = match format {
            NtbFormat::Ntb16 => {
                let h: [u8; NTH16_SIZE] = bytes_at(src, 0)?;
                let mut b = [0u8; NTH32_SIZE];
                b[..NTH16_SIZE].copy_from_slice(&h);
                b
            }
            NtbFormat::Ntb32 => bytes_at(src, 0)?,
        };
        Some(Self::from_bytes(format, &b))
    }

    fn from_bytes(format: NtbFormat, b: &[u8; NTH32_SIZE]) -> Self {
        let (block_length, ndp_index) = match format {
            NtbFormat::Ntb16 => (u32::from(le16(b, 8)), u32::from(le16(b, 10))),
            NtbFormat::Ntb32 => (le32(b, 8), le32(b, 12)),
        };
        Self {
            signature: le32(b, 0),
            header_length: le16(b, 4),
            sequence: le16(b, 6),
            block_length,
            ndp_index,
        }
    }

    /// Encode; the first `format.nth_size()` bytes are the header. A
    /// 16-bit header keeps the low 16 bits of `block_length`/`ndp_index`.
    #[must_use]
    pub fn to_bytes(&self, format: NtbFormat) -> [u8; NTH32_SIZE] {
        let mut b = [0u8; NTH32_SIZE];
        b[0..4].copy_from_slice(&self.signature.to_le_bytes());
        b[4..6].copy_from_slice(&self.header_length.to_le_bytes());
        b[6..8].copy_from_slice(&self.sequence.to_le_bytes());
        match format {
            NtbFormat::Ntb16 => {
                b[8..10].copy_from_slice(&(self.block_length as u16).to_le_bytes());
                b[10..12].copy_from_slice(&(self.ndp_index as u16).to_le_bytes());
            }
            NtbFormat::Ntb32 => {
                b[8..12].copy_from_slice(&self.block_length.to_le_bytes());
                b[12..16].copy_from_slice(&self.ndp_index.to_le_bytes());
            }
        }
        b
    }
}

/// An NDP header, either format (`struct usb_cdc_ncm_ndp16`/`ndp32`
/// without the entries; the 32-bit form's reserved fields are written as
/// zero and ignored on decode).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NdpHeader {
    /// dwSignature.
    pub signature: u32,
    /// wLength: header plus every entry including the null one.
    pub length: u16,
    /// wNextNdpIndex / dwNextNdpIndex (0: last NDP).
    pub next_index: u32,
}

impl NdpHeader {
    /// Decode the NDP header at `offset`; `None` if it runs past the end.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(
        format: NtbFormat,
        src: &B,
        offset: usize,
    ) -> Option<Self> {
        match format {
            NtbFormat::Ntb16 => {
                let b: [u8; NDP16_SIZE] = bytes_at(src, offset)?;
                Some(Self {
                    signature: le32(&b, 0),
                    length: le16(&b, 4),
                    next_index: u32::from(le16(&b, 6)),
                })
            }
            NtbFormat::Ntb32 => {
                let b: [u8; NDP32_SIZE] = bytes_at(src, offset)?;
                Some(Self {
                    signature: le32(&b, 0),
                    length: le16(&b, 4),
                    next_index: le32(&b, 8),
                })
            }
        }
    }

    /// The number of datagram entries `wLength` announces, not counting
    /// the final (null) one, as `cdc_ncm_rx_verify_ndp16`/`32` computes
    /// it: `(wLength - header) / entry - 1`. `None` when `wLength` is
    /// below the format's minimum.
    #[inline]
    #[must_use]
    pub const fn frames(&self, format: NtbFormat) -> Option<usize> {
        if self.length < format.ndp_length_min() {
            return None;
        }
        Some((self.length as usize - format.ndp_size()) / format.dpe_size() - 1)
    }

    /// Encode; the first `format.ndp_size()` bytes are the header.
    #[must_use]
    pub fn to_bytes(&self, format: NtbFormat) -> [u8; NDP32_SIZE] {
        let mut b = [0u8; NDP32_SIZE];
        b[0..4].copy_from_slice(&self.signature.to_le_bytes());
        b[4..6].copy_from_slice(&self.length.to_le_bytes());
        match format {
            NtbFormat::Ntb16 => b[6..8].copy_from_slice(&(self.next_index as u16).to_le_bytes()),
            NtbFormat::Ntb32 => b[8..12].copy_from_slice(&self.next_index.to_le_bytes()),
        }
        b
    }
}

/// A datagram pointer entry (`struct usb_cdc_ncm_dpe16`/`dpe32`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Dpe {
    /// wDatagramIndex / dwDatagramIndex: offset from the start of the NTB.
    pub index: u32,
    /// wDatagramLength / dwDatagramLength.
    pub length: u32,
}

impl Dpe {
    /// The null entry that ends a table.
    pub const NULL: Self = Self {
        index: 0,
        length: 0,
    };

    /// Is this the null entry (CDC NCM 3.7: index or length zero)?
    #[inline]
    #[must_use]
    pub const fn is_null(&self) -> bool {
        self.index == 0 || self.length == 0
    }

    /// Decode the entry at `offset`; `None` if it runs past the end.
    #[inline]
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(
        format: NtbFormat,
        src: &B,
        offset: usize,
    ) -> Option<Self> {
        match format {
            NtbFormat::Ntb16 => {
                let b: [u8; DPE16_SIZE] = bytes_at(src, offset)?;
                Some(Self {
                    index: u32::from(le16(&b, 0)),
                    length: u32::from(le16(&b, 2)),
                })
            }
            NtbFormat::Ntb32 => {
                let b: [u8; DPE32_SIZE] = bytes_at(src, offset)?;
                Some(Self {
                    index: le32(&b, 0),
                    length: le32(&b, 4),
                })
            }
        }
    }

    /// Encode; the first `format.dpe_size()` bytes are the entry.
    #[inline]
    #[must_use]
    pub fn to_bytes(&self, format: NtbFormat) -> [u8; DPE32_SIZE] {
        let mut b = [0u8; DPE32_SIZE];
        match format {
            NtbFormat::Ntb16 => {
                b[0..2].copy_from_slice(&(self.index as u16).to_le_bytes());
                b[2..4].copy_from_slice(&(self.length as u16).to_le_bytes());
            }
            NtbFormat::Ntb32 => {
                b[0..4].copy_from_slice(&self.index.to_le_bytes());
                b[4..8].copy_from_slice(&self.length.to_le_bytes());
            }
        }
        b
    }
}

/// Linux `cdc_ncm_align_tail` as arithmetic: the padding to add at
/// `len` so the next object starts at `ALIGN(len, modulus) + remainder`,
/// capped so `len + pad <= max` (and 0 when `len >= max`). `modulus` must
/// be a non-zero power of two.
#[inline]
#[must_use]
pub const fn align_pad(len: u32, modulus: u32, remainder: u32, max: u32) -> u32 {
    let aligned = (len as u64 + modulus as u64 - 1) & !(modulus as u64 - 1);
    let pad = aligned - len as u64 + remainder as u64;
    if len >= max {
        0
    } else if len as u64 + pad > max as u64 {
        max - len
    } else {
        pad as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn fmt() -> impl Strategy<Value = NtbFormat> {
        prop_oneof![Just(NtbFormat::Ntb16), Just(NtbFormat::Ntb32)]
    }

    #[test]
    fn signatures_spell_the_spec() {
        assert_eq!(&NTH16_SIGN.to_le_bytes(), b"NCMH");
        assert_eq!(&NTH32_SIGN.to_le_bytes(), b"ncmh");
        assert_eq!(&NDP16_NOCRC_SIGN.to_le_bytes(), b"NCM0");
        assert_eq!(&NDP16_CRC_SIGN.to_le_bytes(), b"NCM1");
        assert_eq!(&NDP32_NOCRC_SIGN.to_le_bytes(), b"ncm0");
        assert_eq!(&NDP32_CRC_SIGN.to_le_bytes(), b"ncm1");
        assert_eq!(
            NtbFormat::Ntb16.ndp_length(1),
            usize::from(NDP16_LENGTH_MIN)
        );
        assert_eq!(
            NtbFormat::Ntb32.ndp_length(1),
            usize::from(NDP32_LENGTH_MIN)
        );
    }

    #[test]
    fn frames_matches_verify_ndp() {
        let h = NdpHeader {
            signature: NDP16_NOCRC_SIGN,
            length: 16,
            next_index: 0,
        };
        assert_eq!(h.frames(NtbFormat::Ntb16), Some(1));
        let h = NdpHeader { length: 15, ..h };
        assert_eq!(h.frames(NtbFormat::Ntb16), None);
        let h = NdpHeader { length: 0x20, ..h };
        assert_eq!(h.frames(NtbFormat::Ntb32), Some(1));
        assert_eq!(h.frames(NtbFormat::Ntb16), Some(5));
    }

    #[test]
    fn align_pad_examples() {
        // ALIGN(13, 4) - 13 + 2 = 5.
        assert_eq!(align_pad(13, 4, 2, 100), 5);
        // Already aligned, remainder 0.
        assert_eq!(align_pad(16, 4, 0, 100), 0);
        // Capped at max.
        assert_eq!(align_pad(98, 4, 2, 100), 2);
        assert_eq!(align_pad(100, 4, 2, 100), 0);
        assert_eq!(align_pad(120, 4, 2, 100), 0);
    }

    proptest! {
        #[test]
        fn nth_roundtrip(f in fmt(), sig: u32, hl: u16, seq: u16, bl: u32, ndp: u32) {
            let (bl, ndp) = match f {
                NtbFormat::Ntb16 => (bl & 0xffff, ndp & 0xffff),
                NtbFormat::Ntb32 => (bl, ndp),
            };
            let h = Nth { signature: sig, header_length: hl, sequence: seq, block_length: bl, ndp_index: ndp };
            let b = h.to_bytes(f);
            prop_assert_eq!(Nth::parse(f, &b[..f.nth_size()]), Some(h));
            prop_assert_eq!(Nth::parse(f, &b[..f.nth_size() - 1]), None);
        }

        #[test]
        fn ndp_roundtrip(f in fmt(), sig: u32, len: u16, next: u32, at in 0usize..8) {
            let next = match f { NtbFormat::Ntb16 => next & 0xffff, NtbFormat::Ntb32 => next };
            let h = NdpHeader { signature: sig, length: len, next_index: next };
            let mut v = std::vec![0u8; at];
            v.extend_from_slice(&h.to_bytes(f)[..f.ndp_size()]);
            prop_assert_eq!(NdpHeader::parse(f, &v[..], at), Some(h));
            prop_assert_eq!(NdpHeader::parse(f, &v[..v.len() - 1], at), None);
        }

        #[test]
        fn dpe_roundtrip(f in fmt(), index: u32, length: u32) {
            let (index, length) = match f {
                NtbFormat::Ntb16 => (index & 0xffff, length & 0xffff),
                NtbFormat::Ntb32 => (index, length),
            };
            let e = Dpe { index, length };
            let b = e.to_bytes(f);
            prop_assert_eq!(Dpe::parse(f, &b[..f.dpe_size()], 0), Some(e));
        }

        #[test]
        fn decoders_total(f in fmt(), bytes in proptest::collection::vec(any::<u8>(), 0..40), at: usize) {
            let _ = Nth::parse(f, &bytes[..]);
            let _ = NdpHeader::parse(f, &bytes[..], at);
            let _ = Dpe::parse(f, &bytes[..], at);
            let _ = NdpHeader::parse(f, &bytes[..], at % 48);
            let _ = Dpe::parse(f, &bytes[..], at % 48);
        }

        #[test]
        fn align_pad_model(len in 0u32..70_000, shift in 0u32..12, rem in 0u32..4096, max in 0u32..70_000) {
            let m = 1u32 << shift;
            let rem = rem % m;
            let pad = align_pad(len, m, rem, max);
            if len >= max {
                prop_assert_eq!(pad, 0);
            } else {
                prop_assert!(len + pad <= max);
                let want = len.div_ceil(m) * m - len + rem;
                if len + want <= max {
                    prop_assert_eq!(pad, want);
                    prop_assert_eq!((len + pad) % m, rem);
                } else {
                    prop_assert_eq!(len + pad, max);
                }
            }
        }
    }
}
