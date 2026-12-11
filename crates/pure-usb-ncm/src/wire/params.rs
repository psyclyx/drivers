//! The NTB parameter structure (NCM 1.0 6.2.1, GET_NTB_PARAMETERS reply;
//! Linux `struct usb_cdc_ncm_ntb_parameters`) and the NTB input size
//! (6.2.7, `struct usb_cdc_ncm_ndp_input_size`).

use pure_hw::ByteSource;

/// `bmNtbFormatsSupported` bits (`USB_CDC_NCM_NTB16_SUPPORTED`,
/// `USB_CDC_NCM_NTB32_SUPPORTED`).
pub mod formats {
    /// NTB16 (mandatory).
    pub const NTB16: u16 = 1 << 0;
    /// NTB32.
    pub const NTB32: u16 = 1 << 1;
}

/// The GET_NTB_PARAMETERS reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NtbParameters {
    /// wLength (28).
    pub length: u16,
    /// bmNtbFormatsSupported ([`formats`]).
    pub formats_supported: u16,
    /// dwNtbInMaxSize: the largest IN NTB the device will send.
    pub ntb_in_max_size: u32,
    /// wNdpInDivisor.
    pub ndp_in_divisor: u16,
    /// wNdpInPayloadRemainder.
    pub ndp_in_payload_remainder: u16,
    /// wNdpInAlignment.
    pub ndp_in_alignment: u16,
    /// dwNtbOutMaxSize: the largest OUT NTB the device accepts.
    pub ntb_out_max_size: u32,
    /// wNdpOutDivisor.
    pub ndp_out_divisor: u16,
    /// wNdpOutPayloadRemainder.
    pub ndp_out_payload_remainder: u16,
    /// wNdpOutAlignment.
    pub ndp_out_alignment: u16,
    /// wNtbOutMaxDatagrams (0: no limit; devices before the NCM errata).
    pub ntb_out_max_datagrams: u16,
}

impl NtbParameters {
    /// `sizeof(struct usb_cdc_ncm_ntb_parameters)`.
    pub const SIZE: usize = 28;

    /// Decode the first `n` bytes of a reply; fields beyond them read as
    /// zero, as Linux's zero-allocated `ctx->ncm_parm` does after a short
    /// `usbnet_read_cmd` (it copies only what arrived).
    #[must_use]
    pub fn parse_prefix<B: ByteSource + ?Sized>(src: &B, n: usize) -> Self {
        let n = n.min(src.len()).min(Self::SIZE);
        let mut b = [0u8; Self::SIZE];
        src.read_into(0, &mut b[..n]);
        Self::from_bytes(&b)
    }

    /// Decode a full reply.
    #[must_use]
    pub fn from_bytes(b: &[u8; Self::SIZE]) -> Self {
        let w = |at: usize| u16::from_le_bytes([b[at], b[at + 1]]);
        let d = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        Self {
            length: w(0),
            formats_supported: w(2),
            ntb_in_max_size: d(4),
            ndp_in_divisor: w(8),
            ndp_in_payload_remainder: w(10),
            ndp_in_alignment: w(12),
            // 14: wPadding1.
            ntb_out_max_size: d(16),
            ndp_out_divisor: w(20),
            ndp_out_payload_remainder: w(22),
            ndp_out_alignment: w(24),
            ntb_out_max_datagrams: w(26),
        }
    }

    /// Encode (a device's job; the padding word is zero).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0..2].copy_from_slice(&self.length.to_le_bytes());
        b[2..4].copy_from_slice(&self.formats_supported.to_le_bytes());
        b[4..8].copy_from_slice(&self.ntb_in_max_size.to_le_bytes());
        b[8..10].copy_from_slice(&self.ndp_in_divisor.to_le_bytes());
        b[10..12].copy_from_slice(&self.ndp_in_payload_remainder.to_le_bytes());
        b[12..14].copy_from_slice(&self.ndp_in_alignment.to_le_bytes());
        b[16..20].copy_from_slice(&self.ntb_out_max_size.to_le_bytes());
        b[20..22].copy_from_slice(&self.ndp_out_divisor.to_le_bytes());
        b[22..24].copy_from_slice(&self.ndp_out_payload_remainder.to_le_bytes());
        b[24..26].copy_from_slice(&self.ndp_out_alignment.to_le_bytes());
        b[26..28].copy_from_slice(&self.ntb_out_max_datagrams.to_le_bytes());
        b
    }

    /// Does the device do NTB32?
    #[inline]
    #[must_use]
    pub const fn supports_ntb32(&self) -> bool {
        self.formats_supported & formats::NTB32 != 0
    }
}

/// The SET_NTB_INPUT_SIZE / GET_NTB_INPUT_SIZE payload. Linux sends the
/// 4-byte form (only `dwNtbInMaxSize`); the 8-byte form adds
/// `wNtbInMaxDatagrams` for functions that announce it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NtbInputSize {
    /// dwNtbInMaxSize.
    pub max_size: u32,
    /// wNtbInMaxDatagrams (8-byte form only).
    pub max_datagrams: u16,
}

impl NtbInputSize {
    /// Decode a 4- or 8-byte payload; `None` for any other length.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        match b.len() {
            4 | 8 => Some(Self {
                max_size: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                max_datagrams: if b.len() == 8 {
                    u16::from_le_bytes([b[4], b[5]])
                } else {
                    0
                },
            }),
            _ => None,
        }
    }
    /// The 8-byte form (`wReserved` zero); the 4-byte form is its prefix.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 8] {
        let mut b = [0u8; 8];
        b[0..4].copy_from_slice(&self.max_size.to_le_bytes());
        b[4..6].copy_from_slice(&self.max_datagrams.to_le_bytes());
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn arb() -> impl Strategy<Value = NtbParameters> {
        (
            (
                any::<u16>(),
                any::<u16>(),
                any::<u32>(),
                any::<u16>(),
                any::<u16>(),
                any::<u16>(),
            ),
            (
                any::<u32>(),
                any::<u16>(),
                any::<u16>(),
                any::<u16>(),
                any::<u16>(),
            ),
        )
            .prop_map(
                |((l, f, im, id, ir, ia), (om, od, or, oa, omd))| NtbParameters {
                    length: l,
                    formats_supported: f,
                    ntb_in_max_size: im,
                    ndp_in_divisor: id,
                    ndp_in_payload_remainder: ir,
                    ndp_in_alignment: ia,
                    ntb_out_max_size: om,
                    ndp_out_divisor: od,
                    ndp_out_payload_remainder: or,
                    ndp_out_alignment: oa,
                    ntb_out_max_datagrams: omd,
                },
            )
    }

    proptest! {
        #[test]
        fn params_roundtrip(p in arb()) {
            let b = p.to_bytes();
            prop_assert_eq!(NtbParameters::from_bytes(&b), p);
            prop_assert_eq!(NtbParameters::parse_prefix(&b[..], 28), p);
        }

        #[test]
        fn short_reply_zero_fills(p in arb(), n in 0usize..40) {
            let b = p.to_bytes();
            let got = NtbParameters::parse_prefix(&b[..], n);
            let mut want = [0u8; 28];
            let k = n.min(28);
            want[..k].copy_from_slice(&b[..k]);
            prop_assert_eq!(got, NtbParameters::from_bytes(&want));
        }

        #[test]
        fn input_size_roundtrip(m: u32, d: u16) {
            let s = NtbInputSize { max_size: m, max_datagrams: d };
            let b = s.to_bytes();
            prop_assert_eq!(NtbInputSize::parse(&b), Some(s));
            prop_assert_eq!(NtbInputSize::parse(&b[..4]), Some(NtbInputSize { max_size: m, max_datagrams: 0 }));
            prop_assert_eq!(NtbInputSize::parse(&b[..5]), None);
        }
    }
}
