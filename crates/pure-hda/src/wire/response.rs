//! The 8-byte RIRB entry (HDA 1.0a §4.4.2; Linux `snd_hdac_bus_update_rirb`).
//!
//! Dword 0 is the codec's response; dword 1 (`resp_ex`) carries the codec
//! address in bits 3..0 and the unsolicited flag in bit 4
//! (`AZX_RIRB_EX_UNSOL_EV`). The immediate response register `IR` carries
//! only the first dword; its codec address comes from `IRS`.

/// Bytes of one RIRB entry.
pub const RESPONSE_SIZE: usize = 8;

/// `resp_ex` bit 4: the entry is an unsolicited response (`AZX_RIRB_EX_UNSOL_EV`).
pub const RIRB_EX_UNSOL_EV: u32 = 1 << 4;

/// One RIRB entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Response {
    /// The response dword.
    pub resp: u32,
    /// Response extended: codec address and unsolicited flag.
    pub resp_ex: u32,
}

impl Response {
    /// A solicited response from codec `cad`.
    #[inline]
    #[must_use]
    pub const fn solicited(cad: u8, resp: u32) -> Self {
        Self {
            resp,
            resp_ex: (cad & 0xf) as u32,
        }
    }
    /// An unsolicited response from codec `cad`.
    #[inline]
    #[must_use]
    pub const fn unsolicited(cad: u8, resp: u32) -> Self {
        Self {
            resp,
            resp_ex: (cad & 0xf) as u32 | RIRB_EX_UNSOL_EV,
        }
    }
    /// From the little-endian bytes of an entry.
    #[inline]
    #[must_use]
    pub const fn from_le_bytes(b: [u8; RESPONSE_SIZE]) -> Self {
        Self {
            resp: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            resp_ex: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        }
    }
    /// To the little-endian bytes of an entry.
    #[inline]
    #[must_use]
    pub const fn to_le_bytes(self) -> [u8; RESPONSE_SIZE] {
        let r = self.resp.to_le_bytes();
        let e = self.resp_ex.to_le_bytes();
        [r[0], r[1], r[2], r[3], e[0], e[1], e[2], e[3]]
    }
    /// Codec address (`res_ex & 0xf`).
    #[inline(always)]
    #[must_use]
    pub const fn cad(self) -> u8 {
        (self.resp_ex & 0xf) as u8
    }
    /// Is this an unsolicited response?
    #[inline(always)]
    #[must_use]
    pub const fn is_unsolicited(self) -> bool {
        self.resp_ex & RIRB_EX_UNSOL_EV != 0
    }
    /// Decode the response dword as an unsolicited response.
    #[inline]
    #[must_use]
    pub const fn unsol(self) -> UnsolResponse {
        UnsolResponse(self.resp)
    }
}

/// The response dword of an unsolicited response (HDA 1.0a §7.3.3.14;
/// `AC_UNSOL_RES_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct UnsolResponse(pub u32);

impl UnsolResponse {
    /// Tag the driver assigned with `SET_UNSOLICITED_ENABLE` (`AC_UNSOL_RES_TAG`, bits 31..26).
    #[inline(always)]
    #[must_use]
    pub const fn tag(self) -> u8 {
        ((self.0 >> 26) & 0x3f) as u8
    }
    /// Sub-tag (`AC_UNSOL_RES_SUBTAG`, bits 25..21).
    #[inline(always)]
    #[must_use]
    pub const fn subtag(self) -> u8 {
        ((self.0 >> 21) & 0x1f) as u8
    }
    /// Device entry for DP 1.2 MST (`AC_UNSOL_RES_DE`, bits 20..15).
    #[inline(always)]
    #[must_use]
    pub const fn device_entry(self) -> u8 {
        ((self.0 >> 15) & 0x3f) as u8
    }
    /// Presence detect changed (`AC_UNSOL_RES_PD`, bit 0).
    #[inline(always)]
    #[must_use]
    pub const fn presence_detect(self) -> bool {
        self.0 & 1 != 0
    }
    /// ELD data valid (`AC_UNSOL_RES_ELDV`, bit 1).
    #[inline(always)]
    #[must_use]
    pub const fn eld_valid(self) -> bool {
        self.0 & 2 != 0
    }
    /// Inactive (`AC_UNSOL_RES_IA`, bit 2).
    #[inline(always)]
    #[must_use]
    pub const fn inactive(self) -> bool {
        self.0 & 4 != 0
    }
    /// Compose the dword a codec sends for a pin sense change with `tag`.
    #[inline]
    #[must_use]
    pub const fn pin_sense(tag: u8, presence: bool) -> Self {
        Self((((tag & 0x3f) as u32) << 26) | presence as u32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout() {
        let r = Response::unsolicited(3, UnsolResponse::pin_sense(0x21, true).0);
        assert_eq!(r.cad(), 3);
        assert!(r.is_unsolicited());
        assert_eq!(r.unsol().tag(), 0x21);
        assert!(r.unsol().presence_detect());
        assert_eq!(r.resp_ex, 0x13);
        let s = Response::solicited(0, 0x1af4_0022);
        assert!(!s.is_unsolicited());
        assert_eq!(Response::from_le_bytes(s.to_le_bytes()), s);
    }

    proptest! {
        #[test]
        fn bytes_roundtrip(resp: u32, resp_ex: u32) {
            let r = Response { resp, resp_ex };
            prop_assert_eq!(Response::from_le_bytes(r.to_le_bytes()), r);
            prop_assert_eq!(u32::from(r.cad()), resp_ex & 0xf);
            prop_assert_eq!(r.is_unsolicited(), resp_ex & 0x10 != 0);
            let u = r.unsol();
            prop_assert_eq!(u32::from(u.tag()), resp >> 26);
            prop_assert_eq!(u32::from(u.subtag()), (resp >> 21) & 0x1f);
        }
    }
}
