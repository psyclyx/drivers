//! The ten-byte header every TPM command and response starts with
//! (TPM 2.0 Part 1 §18; Linux `struct tpm_header`).
//!
//! Big-endian: a 16-bit tag (`TPM2_ST_*`), a 32-bit total length including
//! the header, and a 32-bit command code (request) or response code
//! (response). Linux's `tpm_buf_reset()` writes it, `tpm_try_transmit()`
//! reads `length`/`ordinal` and checks the response's length against the
//! bytes received.

/// `TPM_HEADER_SIZE`.
pub const HEADER_SIZE: usize = 10;

/// `TPM2_ST_*` structure tags (Linux `enum tpm2_structures`), plus the
/// TPM 1.2 request tag `tpm2_probe` distinguishes a 1.2 chip by.
pub mod st {
    /// `TPM2_ST_NO_SESSIONS`.
    pub const NO_SESSIONS: u16 = 0x8001;
    /// `TPM2_ST_SESSIONS`.
    pub const SESSIONS: u16 = 0x8002;
    /// `TPM2_ST_CREATION`.
    pub const CREATION: u16 = 0x8021;
    /// `TPM_TAG_RQU_COMMAND` (TPM 1.2 request).
    pub const TPM1_RQU_COMMAND: u16 = 193;
    /// `TPM_TAG_RSP_COMMAND` (TPM 1.2 response).
    pub const TPM1_RSP_COMMAND: u16 = 196;
}

/// `TPM2_CC_*` command codes (Linux `enum tpm2_command_codes`).
pub mod cc {
    /// `TPM2_CC_FIRST`.
    pub const FIRST: u32 = 0x011F;
    /// `TPM2_CC_HIERARCHY_CONTROL`.
    pub const HIERARCHY_CONTROL: u32 = 0x0121;
    /// `TPM2_CC_HIERARCHY_CHANGE_AUTH`.
    pub const HIERARCHY_CHANGE_AUTH: u32 = 0x0129;
    /// `TPM2_CC_CREATE_PRIMARY`.
    pub const CREATE_PRIMARY: u32 = 0x0131;
    /// `TPM2_CC_SEQUENCE_COMPLETE`.
    pub const SEQUENCE_COMPLETE: u32 = 0x013E;
    /// `TPM2_CC_PCR_Reset`.
    pub const PCR_RESET: u32 = 0x013D;
    /// `TPM2_CC_SELF_TEST`.
    pub const SELF_TEST: u32 = 0x0143;
    /// `TPM2_CC_STARTUP`.
    pub const STARTUP: u32 = 0x0144;
    /// `TPM2_CC_SHUTDOWN`.
    pub const SHUTDOWN: u32 = 0x0145;
    /// `TPM2_CC_NV_READ`.
    pub const NV_READ: u32 = 0x014E;
    /// `TPM2_CC_CREATE`.
    pub const CREATE: u32 = 0x0153;
    /// `TPM2_CC_LOAD`.
    pub const LOAD: u32 = 0x0157;
    /// `TPM2_CC_SEQUENCE_UPDATE`.
    pub const SEQUENCE_UPDATE: u32 = 0x015C;
    /// `TPM2_CC_UNSEAL`.
    pub const UNSEAL: u32 = 0x015E;
    /// `TPM2_CC_CONTEXT_LOAD`.
    pub const CONTEXT_LOAD: u32 = 0x0161;
    /// `TPM2_CC_CONTEXT_SAVE`.
    pub const CONTEXT_SAVE: u32 = 0x0162;
    /// `TPM2_CC_FLUSH_CONTEXT`.
    pub const FLUSH_CONTEXT: u32 = 0x0165;
    /// `TPM2_CC_READ_PUBLIC`.
    pub const READ_PUBLIC: u32 = 0x0173;
    /// `TPM2_CC_START_AUTH_SESS`.
    pub const START_AUTH_SESS: u32 = 0x0176;
    /// `TPM2_CC_VERIFY_SIGNATURE`.
    pub const VERIFY_SIGNATURE: u32 = 0x0177;
    /// `TPM2_CC_GET_CAPABILITY`.
    pub const GET_CAPABILITY: u32 = 0x017A;
    /// `TPM2_CC_GET_RANDOM`.
    pub const GET_RANDOM: u32 = 0x017B;
    /// `TPM2_CC_PCR_READ`.
    pub const PCR_READ: u32 = 0x017E;
    /// `TPM2_CC_PolicyPCR`.
    pub const POLICY_PCR: u32 = 0x017F;
    /// `TPM2_CC_PCR_EXTEND`.
    pub const PCR_EXTEND: u32 = 0x0182;
    /// `TPM2_CC_EVENT_SEQUENCE_COMPLETE`.
    pub const EVENT_SEQUENCE_COMPLETE: u32 = 0x0185;
    /// `TPM2_CC_HASH_SEQUENCE_START`.
    pub const HASH_SEQUENCE_START: u32 = 0x0186;
    /// `TPM2_CC_PolicyGetDigest`.
    pub const POLICY_GET_DIGEST: u32 = 0x0189;
    /// `TPM2_CC_CREATE_LOADED`.
    pub const CREATE_LOADED: u32 = 0x0191;
    /// `TPM2_CC_LAST` (spec 1.36).
    pub const LAST: u32 = 0x0193;
    /// TPM 1.2 `TPM_ORD_GetTicks`, the command `probe_itpm()` sends.
    pub const TPM1_GET_TICKS: u32 = 0xf1;
}

/// A decoded header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Header {
    /// `TPM2_ST_*`.
    pub tag: u16,
    /// Total length in bytes, header included.
    pub length: u32,
    /// Command code on a request, response code on a response.
    pub code: u32,
}

impl Header {
    /// A header.
    #[inline]
    #[must_use]
    pub const fn new(tag: u16, length: u32, code: u32) -> Self {
        Self { tag, length, code }
    }
    /// Encode big-endian.
    #[inline]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; HEADER_SIZE] {
        let t = self.tag.to_be_bytes();
        let l = self.length.to_be_bytes();
        let c = self.code.to_be_bytes();
        [t[0], t[1], l[0], l[1], l[2], l[3], c[0], c[1], c[2], c[3]]
    }
    /// Decode from the first ten bytes.
    #[inline]
    #[must_use]
    pub const fn from_bytes(b: [u8; HEADER_SIZE]) -> Self {
        Self {
            tag: u16::from_be_bytes([b[0], b[1]]),
            length: u32::from_be_bytes([b[2], b[3], b[4], b[5]]),
            code: u32::from_be_bytes([b[6], b[7], b[8], b[9]]),
        }
    }
    /// Decode from the start of a slice; `None` if it is shorter than a
    /// header.
    #[inline]
    #[must_use]
    pub fn parse(buf: &[u8]) -> Option<Self> {
        let b: [u8; HEADER_SIZE] = buf.get(..HEADER_SIZE)?.try_into().ok()?;
        Some(Self::from_bytes(b))
    }
    /// Write into the start of a slice (which must hold ten bytes).
    #[inline]
    pub fn write(self, buf: &mut [u8]) {
        buf[..HEADER_SIZE].copy_from_slice(&self.to_bytes());
    }
    /// Is this a TPM 2.0 tag (`tpm2_probe`: a response tagged
    /// `TPM2_ST_NO_SESSIONS` means a 2.0 chip)?
    #[inline]
    #[must_use]
    pub const fn is_tpm2(self) -> bool {
        matches!(self.tag, st::NO_SESSIONS | st::SESSIONS)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_startup_bytes() {
        // tpm2_startup(): TPM2_ST_NO_SESSIONS, 12 bytes, TPM2_CC_STARTUP.
        let h = Header::new(st::NO_SESSIONS, 12, cc::STARTUP);
        assert_eq!(h.to_bytes(), [0x80, 0x01, 0, 0, 0, 12, 0, 0, 0x01, 0x44]);
        assert!(h.is_tpm2());
        assert!(!Header::new(st::TPM1_RSP_COMMAND, 10, 0).is_tpm2());
        assert_eq!(Header::parse(&[0; 9]), None);
        let mut b = [0u8; 12];
        h.write(&mut b);
        assert_eq!(Header::parse(&b), Some(h));
    }

    proptest! {
        #[test]
        fn roundtrip(tag: u16, length: u32, code: u32) {
            let h = Header::new(tag, length, code);
            prop_assert_eq!(Header::from_bytes(h.to_bytes()), h);
            prop_assert_eq!(&h.to_bytes()[2..6], &length.to_be_bytes()[..]);
        }
    }
}
