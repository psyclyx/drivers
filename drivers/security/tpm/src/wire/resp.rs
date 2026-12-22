//! Response decoders for the commands in [`super::cmd`] (`tpm2-cmd.c`:
//! `struct tpm2_get_random_out`, `tpm2_pcr_read_out`, `tpm2_get_cap_out`,
//! `tpm2_get_pcr_allocation`).
//!
//! Each decoder takes the response bytes (cut to the header's length) and
//! reads from after the header; a short response is `BufError::Truncated`
//! where Linux returns `-EFAULT`.

use super::alg::Alg;
use super::buf::{BufError, RespReader};
use super::header::{HEADER_SIZE, st};

/// `TPM2_MAX_PCR_BANKS`.
pub const MAX_PCR_BANKS: usize = 8;

/// `tpm2_get_random`'s `struct tpm2_get_random_out`: the random bytes.
///
/// Skips the four-byte parameter size of a `TPM2_ST_SESSIONS` response.
/// Returns the slice of random bytes; `recd` is clamped to `want`
/// (`min_t(u32, be16_to_cpu(out->size), num_bytes)`).
pub fn get_random(resp: &[u8], want: usize) -> Result<&[u8], BufError> {
    let mut r = RespReader::at(resp, HEADER_SIZE);
    if r.header()?.tag == st::SESSIONS {
        r.u32()?;
    }
    let size = usize::from(r.u16()?);
    r.bytes(size.min(want))
}

/// `tpm2_pcr_read`'s `struct tpm2_pcr_read_out`: the one digest.
///
/// Returns the digest bytes; `digest_size` is what the TPM said.
pub fn pcr_read(resp: &[u8]) -> Result<&[u8], BufError> {
    let mut r = RespReader::at(resp, HEADER_SIZE);
    let _update_cnt = r.u32()?;
    let _pcr_selects_cnt = r.u32()?;
    let _hash_alg = r.u16()?;
    let select_size = usize::from(r.u8()?);
    r.bytes(select_size)?;
    let _digests_cnt = r.u32()?;
    let size = usize::from(r.u16()?);
    r.bytes(size)
}

/// `tpm2_get_tpm_pt`'s `struct tpm2_get_cap_out`: the value of one
/// `TPM_PT_*` property. `Ok(None)` when the TPM answered an empty list
/// ("Infineon TPM2.0 returns ... a zero length list in field upgrade
/// mode", `-ENODATA`).
pub fn tpm_pt(resp: &[u8]) -> Result<Option<(u32, u32)>, BufError> {
    let mut r = RespReader::at(resp, HEADER_SIZE);
    let _more_data = r.u8()?;
    let _cap = r.u32()?;
    let count = r.u32()?;
    if count == 0 {
        return Ok(None);
    }
    let property = r.u32()?;
    let value = r.u32()?;
    Ok(Some((property, value)))
}

/// One `TPMS_PCR_SELECTION` (Linux `struct tpm2_pcr_selection`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PcrSelection {
    /// The bank.
    pub alg: Alg,
    /// `sizeOfSelect` bytes of bitmap, at most 8 kept.
    pub size_of_select: u8,
    /// The bitmap (bytes beyond `size_of_select` are zero).
    pub select: [u8; 8],
}

impl PcrSelection {
    /// The next selection of a response.
    pub(crate) fn read(r: &mut RespReader<'_>) -> Result<Self, BufError> {
        let alg = Alg(r.u16()?);
        let size_of_select = r.u8()?;
        let bits = r.bytes(usize::from(size_of_select))?;
        let mut select = [0; 8];
        for (d, s) in select.iter_mut().zip(bits) {
            *d = *s;
        }
        Ok(Self {
            alg,
            size_of_select,
            select,
        })
    }
    /// Is any PCR selected (`memchr_inv(pcr_select, 0, size)`)?
    #[inline]
    #[must_use]
    pub fn any_selected(&self) -> bool {
        self.select.iter().any(|b| *b != 0)
    }
}

/// `struct tpm_bank_info`: an allocated PCR bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct BankInfo {
    /// `alg_id`.
    pub alg: Alg,
    /// `digest_size`; zero until known (Linux reads PCR 0 for an unknown
    /// algorithm: `tpm2_init_bank_info`).
    pub digest_size: u16,
}

/// The allocated banks (`chip->allocated_banks[]`, `nr_allocated_banks`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Banks {
    /// Banks in the TPM's order.
    pub banks: [BankInfo; MAX_PCR_BANKS],
    /// How many are valid.
    pub count: u8,
}

impl Banks {
    /// Append the bank for `alg`. The caller has made sure there is room.
    pub(crate) fn add(&mut self, alg: Alg) -> Result<(), AllocationError> {
        if self.find(alg).is_some() {
            return Err(AllocationError::DuplicateBank(alg));
        }
        self.banks[usize::from(self.count)] = BankInfo {
            alg,
            digest_size: alg.digest_size().unwrap_or(0),
        };
        self.count += 1;
        Ok(())
    }
    /// The valid banks.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[BankInfo] {
        &self.banks[..usize::from(self.count)]
    }
    /// The bank for `alg`, if allocated.
    #[inline]
    #[must_use]
    pub fn find(&self, alg: Alg) -> Option<&BankInfo> {
        self.as_slice().iter().find(|b| b.alg == alg)
    }
    /// The digest sizes in bank order, for [`super::cmd::pcr_extend`].
    #[inline]
    #[must_use]
    pub fn sizes(&self) -> [u16; MAX_PCR_BANKS] {
        let mut s = [0u16; MAX_PCR_BANKS];
        for (i, b) in self.as_slice().iter().enumerate() {
            s[i] = b.digest_size;
        }
        s
    }
}

/// What went wrong with a PCR allocation response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AllocationError {
    /// Short response.
    Buf(BufError),
    /// More banks than `TPM2_MAX_PCR_BANKS` ("out of bank capacity").
    TooManyBanks(u32),
    /// The same algorithm twice ("duplicate PCR bank for algorithm").
    DuplicateBank(Alg),
}

impl From<BufError> for AllocationError {
    fn from(e: BufError) -> Self {
        Self::Buf(e)
    }
}

/// `tpm2_get_pcr_allocation`'s parse of `TPM2_CAP_PCRS`: every bank with
/// at least one PCR selected, with the digest size filled where Linux
/// knows the algorithm (`tpm2_hash_map`) and zero otherwise.
pub fn pcr_allocation(resp: &[u8]) -> Result<Banks, AllocationError> {
    let mut r = RespReader::at(resp, HEADER_SIZE);
    let _more_data = r.u8()?;
    let _cap = r.u32()?;
    let nr_possible = r.u32()?;
    if nr_possible > MAX_PCR_BANKS as u32 {
        return Err(AllocationError::TooManyBanks(nr_possible));
    }
    let mut banks = Banks::default();
    for _ in 0..nr_possible {
        let sel = PcrSelection::read(&mut r)?;
        if sel.any_selected() {
            banks.add(sel.alg)?;
        }
    }
    Ok(banks)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::header::{Header, st};
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn resp(tag: u16, body: &[u8]) -> Vec<u8> {
        let mut v = Header::new(tag, (HEADER_SIZE + body.len()) as u32, 0)
            .to_bytes()
            .to_vec();
        v.extend_from_slice(body);
        v
    }

    #[test]
    fn random_and_pt() {
        let r = resp(st::NO_SESSIONS, &[0, 4, 1, 2, 3, 4]);
        assert_eq!(get_random(&r, 8).unwrap(), &[1, 2, 3, 4]);
        assert_eq!(get_random(&r, 2).unwrap(), &[1, 2]);
        // A sessions response carries the parameter size first.
        let r = resp(st::SESSIONS, &[0, 0, 0, 6, 0, 4, 1, 2, 3, 4]);
        assert_eq!(get_random(&r, 8).unwrap(), &[1, 2, 3, 4]);
        // A lying size is truncated, not read past the end.
        let r = resp(st::NO_SESSIONS, &[0, 40, 1, 2]);
        assert!(matches!(
            get_random(&r, 40),
            Err(BufError::Truncated { .. })
        ));

        let r = resp(
            st::NO_SESSIONS,
            &[1, 0, 0, 0, 6, 0, 0, 0, 1, 0, 0, 1, 0x29, 0, 0, 0, 90],
        );
        assert_eq!(tpm_pt(&r).unwrap(), Some((0x129, 90)));
        let r = resp(st::NO_SESSIONS, &[0, 0, 0, 0, 6, 0, 0, 0, 0]);
        assert_eq!(tpm_pt(&r).unwrap(), None);
    }

    #[test]
    fn pcr_read_out() {
        let mut body = vec![
            0, 0, 0, 5, 0, 0, 0, 1, 0, 0x0b, 3, 1, 0, 0, 0, 0, 0, 1, 0, 32,
        ];
        body.extend_from_slice(&[0xaa; 32]);
        let r = resp(st::NO_SESSIONS, &body);
        assert_eq!(pcr_read(&r).unwrap(), &[0xaa; 32]);
        assert!(pcr_read(&r[..30]).is_err());
    }

    #[test]
    fn allocation() {
        // Two possible banks, SHA1 unallocated (all-zero select), SHA256 and
        // an unknown algorithm allocated.
        let body = [
            0, 0, 0, 0, 5, 0, 0, 0, 3, //
            0, 0x04, 3, 0, 0, 0, //
            0, 0x0b, 3, 0xff, 0xff, 0xff, //
            0x00, 0x99, 3, 0x01, 0, 0,
        ];
        let b = pcr_allocation(&resp(st::NO_SESSIONS, &body)).unwrap();
        assert_eq!(b.count, 2);
        assert_eq!(
            b.as_slice()[0],
            BankInfo {
                alg: Alg::SHA256,
                digest_size: 32
            }
        );
        assert_eq!(
            b.as_slice()[1],
            BankInfo {
                alg: Alg(0x99),
                digest_size: 0
            }
        );
        assert_eq!(b.sizes()[..2], [32, 0]);
        assert!(b.find(Alg::SHA1).is_none());
        let dup = [
            0, 0, 0, 0, 5, 0, 0, 0, 2, 0, 0x0b, 3, 1, 0, 0, 0, 0x0b, 3, 1, 0, 0,
        ];
        assert_eq!(
            pcr_allocation(&resp(st::NO_SESSIONS, &dup)),
            Err(AllocationError::DuplicateBank(Alg::SHA256))
        );
        let many = [0, 0, 0, 0, 5, 0, 0, 0, 9];
        assert_eq!(
            pcr_allocation(&resp(st::NO_SESSIONS, &many)),
            Err(AllocationError::TooManyBanks(9))
        );
        let short = [0, 0, 0, 0, 5, 0, 0, 0, 1, 0, 0x0b];
        assert!(matches!(
            pcr_allocation(&resp(st::NO_SESSIONS, &short)),
            Err(AllocationError::Buf(BufError::Truncated { .. }))
        ));
    }

    proptest! {
        #[test]
        fn random_clamps(size in 0u16..=64, want in 0usize..80, tail in 0usize..8) {
            let mut body = size.to_be_bytes().to_vec();
            body.extend((0..usize::from(size) + tail).map(|i| i as u8));
            let r = resp(st::NO_SESSIONS, &body);
            let got = get_random(&r, want).unwrap();
            prop_assert_eq!(got.len(), usize::from(size).min(want));
            prop_assert_eq!(got, &body[2..2 + got.len()]);
        }
    }
}
