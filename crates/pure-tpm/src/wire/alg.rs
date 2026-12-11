//! Hash algorithm ids (TPM 2.0 Part 2 §6.3 `TPM_ALG_ID`; Linux `enum
//! tpm_algorithms`, `tpm2_hash_map[]`, `hash_digest_size[]`).

/// `TPM2_MAX_DIGEST_SIZE`: SHA-512, the largest digest in the TCG
/// algorithm registry.
pub const MAX_DIGEST_SIZE: usize = 64;

/// A `TPM_ALG_ID`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Alg(pub u16);

impl Alg {
    /// `TPM_ALG_ERROR`.
    pub const ERROR: Self = Self(0x0000);
    /// `TPM_ALG_SHA1`.
    pub const SHA1: Self = Self(0x0004);
    /// `TPM_ALG_AES`.
    pub const AES: Self = Self(0x0006);
    /// `TPM_ALG_KEYEDHASH`.
    pub const KEYEDHASH: Self = Self(0x0008);
    /// `TPM_ALG_SHA256`.
    pub const SHA256: Self = Self(0x000B);
    /// `TPM_ALG_SHA384`.
    pub const SHA384: Self = Self(0x000C);
    /// `TPM_ALG_SHA512`.
    pub const SHA512: Self = Self(0x000D);
    /// `TPM_ALG_NULL`.
    pub const NULL: Self = Self(0x0010);
    /// `TPM_ALG_SM3_256`.
    pub const SM3_256: Self = Self(0x0012);
    /// `TPM_ALG_ECC`.
    pub const ECC: Self = Self(0x0023);
    /// `TPM_ALG_CFB`.
    pub const CFB: Self = Self(0x0043);

    /// The digest size of a hash algorithm Linux knows (`tpm2_hash_map`
    /// → `hash_digest_size`), `None` for anything else (Linux then reads
    /// PCR 0 of that bank to learn it: `tpm2_init_bank_info`).
    #[inline]
    #[must_use]
    pub const fn digest_size(self) -> Option<u16> {
        match self {
            Self::SHA1 => Some(20),
            Self::SHA256 | Self::SM3_256 => Some(32),
            Self::SHA384 => Some(48),
            Self::SHA512 => Some(64),
            _ => None,
        }
    }
}

/// A digest with its bank (Linux `struct tpm_digest`): the algorithm and
/// up to [`MAX_DIGEST_SIZE`] bytes, of which the bank's digest size are
/// meaningful.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Digest {
    /// The bank.
    pub alg: Alg,
    /// The value; bytes beyond the bank's size are ignored.
    pub bytes: [u8; MAX_DIGEST_SIZE],
}

impl Digest {
    /// A zero digest in `alg`'s bank.
    #[inline]
    #[must_use]
    pub const fn zero(alg: Alg) -> Self {
        Self {
            alg,
            bytes: [0; MAX_DIGEST_SIZE],
        }
    }
    /// A digest from `bytes` (truncated to [`MAX_DIGEST_SIZE`]).
    #[inline]
    #[must_use]
    pub fn new(alg: Alg, bytes: &[u8]) -> Self {
        let mut d = Self::zero(alg);
        let n = bytes.len().min(MAX_DIGEST_SIZE);
        d.bytes[..n].copy_from_slice(&bytes[..n]);
        d
    }
    /// The meaningful bytes, for a bank whose size is known.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        let n = self.alg.digest_size().map_or(MAX_DIGEST_SIZE, usize::from);
        &self.bytes[..n]
    }
}

impl Default for Digest {
    fn default() -> Self {
        Self::zero(Alg::SHA256)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sizes_match_hash_info() {
        assert_eq!(Alg::SHA1.digest_size(), Some(20));
        assert_eq!(Alg::SHA256.digest_size(), Some(32));
        assert_eq!(Alg::SHA384.digest_size(), Some(48));
        assert_eq!(Alg::SHA512.digest_size(), Some(64));
        assert_eq!(Alg::SM3_256.digest_size(), Some(32));
        assert_eq!(Alg::NULL.digest_size(), None);
        assert_eq!(Digest::new(Alg::SHA1, &[1; 30]).as_slice().len(), 20);
        assert_eq!(Digest::new(Alg(0x99), &[1; 70]).as_slice().len(), 64);
        assert_eq!(Digest::default().alg, Alg::SHA256);
    }
}
