//! Command encoders: the TPM 2.0 commands Linux's kernel-internal callers
//! build (`tpm2-cmd.c`: `tpm2_startup`, `tpm2_shutdown`, `tpm2_do_selftest`,
//! `tpm2_get_random`, `tpm2_pcr_read`, `tpm2_pcr_extend`, `tpm2_get_tpm_pt`,
//! `tpm2_get_pcr_allocation`, `tpm2_probe`; `include/linux/tpm.h`:
//! `tpm_buf_append_empty_auth`).
//!
//! Each encoder takes the caller's buffer and returns the command length
//! (`Err(BufError::Overflow)` if it does not fit). Nothing allocates.

use super::alg::{Alg, Digest};
use super::buf::{BufError, CmdWriter};
use super::header::{cc, st};

/// `TPM_MAX_RNG_DATA`: the most random bytes one `tpm_get_random()` asks for.
pub const MAX_RNG_DATA: usize = 128;
/// `TPM2_PLATFORM_PCR`: PCR indices below this are the usual 24.
pub const PLATFORM_PCR: u32 = 24;
/// `TPM2_PCR_SELECT_MIN`: bytes in a PCR select bitmap for 24 PCRs.
pub const PCR_SELECT_MIN: u8 = 3;
/// `TPM2_RS_PW`: the password session handle.
pub const RS_PW: u32 = 0x4000_0009;
/// `TPM2_RH_NULL`.
pub const RH_NULL: u32 = 0x4000_0007;
/// Bytes of `tpm_buf_append_empty_auth`: u32 size (9), handle, u16 nonce
/// length, u8 attributes, u16 hmac length.
pub const EMPTY_AUTH_SIZE: usize = 4 + 9;

/// `TPM2_CAP_*` capability selectors (Linux `enum tpm2_capabilities`).
pub mod cap {
    /// `TPM2_CAP_HANDLES`.
    pub const HANDLES: u32 = 1;
    /// `TPM2_CAP_COMMANDS`.
    pub const COMMANDS: u32 = 2;
    /// `TPM2_CAP_PCRS`.
    pub const PCRS: u32 = 5;
    /// `TPM2_CAP_TPM_PROPERTIES`.
    pub const TPM_PROPERTIES: u32 = 6;
}

/// `TPM2_PT_*` properties (Linux `enum tpm2_pt_props`), the ones the
/// driver and tests use.
pub mod pt {
    /// `TPM2_PT_FIXED` group base.
    pub const FIXED: u32 = 0x100;
    /// `TPM2_PT_FAMILY_INDICATOR`: "2.0\0" as a u32.
    pub const FAMILY_INDICATOR: u32 = FIXED;
    /// `TPM2_PT_LEVEL`.
    pub const LEVEL: u32 = FIXED + 1;
    /// `TPM2_PT_REVISION`.
    pub const REVISION: u32 = FIXED + 2;
    /// `TPM2_PT_MANUFACTURER`.
    pub const MANUFACTURER: u32 = FIXED + 5;
    /// `TPM2_PT_VENDOR_STRING_1`.
    pub const VENDOR_STRING_1: u32 = FIXED + 6;
    /// `TPM2_PT_FIRMWARE_VERSION_1`.
    pub const FIRMWARE_VERSION_1: u32 = FIXED + 11;
    /// `TPM2_PT_INPUT_BUFFER`.
    pub const INPUT_BUFFER: u32 = FIXED + 13;
    /// `TPM2_PT_PCR_COUNT`.
    pub const PCR_COUNT: u32 = FIXED + 18;
    /// `TPM2_PT_MAX_COMMAND_SIZE`.
    pub const MAX_COMMAND_SIZE: u32 = FIXED + 30;
    /// `TPM2_PT_MAX_RESPONSE_SIZE`.
    pub const MAX_RESPONSE_SIZE: u32 = FIXED + 31;
    /// `TPM2_PT_MAX_DIGEST`.
    pub const MAX_DIGEST: u32 = FIXED + 32;
    /// `TPM2_PT_TOTAL_COMMANDS` (`TPM_PT_TOTAL_COMMANDS`, 0x129): what
    /// `tpm2_probe` and `tpm2_get_cc_attrs_tbl` ask for.
    pub const TOTAL_COMMANDS: u32 = FIXED + 41;
    /// `TPM2_PT_VAR` group base.
    pub const VAR: u32 = 0x200;
    /// `TPM2_PT_PERMANENT`.
    pub const PERMANENT: u32 = VAR;
    /// `TPM2_PT_STARTUP_CLEAR`.
    pub const STARTUP_CLEAR: u32 = VAR + 1;
}

/// `TPM2_SU_*` (Linux `enum tpm2_startup_types`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u16)]
pub enum StartupType {
    /// `TPM2_SU_CLEAR`.
    Clear = 0x0000,
    /// `TPM2_SU_STATE`.
    State = 0x0001,
}

/// `tpm2_startup`: `TPM2_Startup(su)`.
pub fn startup(buf: &mut [u8], su: StartupType) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::STARTUP)?;
    w.append_u16(su as u16);
    w.finish()
}

/// `tpm2_shutdown`: `TPM2_Shutdown(su)`.
pub fn shutdown(buf: &mut [u8], su: StartupType) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::SHUTDOWN)?;
    w.append_u16(su as u16);
    w.finish()
}

/// `tpm2_do_selftest`: `TPM2_SelfTest(fullTest)`.
pub fn self_test(buf: &mut [u8], full: bool) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::SELF_TEST)?;
    w.append_u8(u8::from(full));
    w.finish()
}

/// `tpm2_get_random` (without an HMAC session): `TPM2_GetRandom(bytes)`
/// tagged `TPM2_ST_NO_SESSIONS`.
pub fn get_random(buf: &mut [u8], bytes: u16) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::GET_RANDOM)?;
    w.append_u16(bytes);
    w.finish()
}

/// The PCR select bitmap for one PCR (`pcr_select[pcr_idx >> 3] = 1 <<
/// (pcr_idx & 0x7)`). `pcr` must be below [`PLATFORM_PCR`].
#[inline]
#[must_use]
pub const fn pcr_select(pcr: u32) -> [u8; PCR_SELECT_MIN as usize] {
    let mut sel = [0u8; PCR_SELECT_MIN as usize];
    if pcr < PLATFORM_PCR {
        sel[(pcr >> 3) as usize] = 1 << (pcr & 7);
    }
    sel
}

/// `tpm2_pcr_read`: `TPM2_PCR_Read` of one PCR in one bank.
pub fn pcr_read(buf: &mut [u8], pcr: u32, alg: Alg) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::PCR_READ)?;
    w.append_u32(1)
        .append_u16(alg.0)
        .append_u8(PCR_SELECT_MIN)
        .append(&pcr_select(pcr));
    w.finish()
}

/// `tpm_buf_append_empty_auth`: the password session with an empty
/// password.
pub fn append_empty_auth(w: &mut CmdWriter<'_>) {
    w.append_u32(9)
        .append_u32(RS_PW)
        .append_u16(0)
        .append_u8(0)
        .append_u16(0);
}

/// `tpm2_pcr_extend` with `disable_pcr_integrity` (no HMAC session):
/// `TPM2_PCR_Extend(pcr, TPML_DIGEST_VALUES)` under the empty password
/// session. `sizes[i]` is bank `i`'s digest size (what
/// `chip->allocated_banks[i].digest_size` holds); the digests must be in
/// the bank order of the allocation.
pub fn pcr_extend(
    buf: &mut [u8],
    pcr: u32,
    digests: &[Digest],
    sizes: &[u16],
) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::SESSIONS, cc::PCR_EXTEND)?;
    w.append_handle(pcr);
    append_empty_auth(&mut w);
    w.append_u32(digests.len() as u32);
    for (d, &size) in digests.iter().zip(sizes) {
        let n = usize::from(size).min(d.bytes.len());
        w.append_u16(d.alg.0).append(&d.bytes[..n]);
    }
    w.finish()
}

/// `TPM2_GetCapability(capability, property, count)`.
pub fn get_capability(
    buf: &mut [u8],
    capability: u32,
    property: u32,
    count: u32,
) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::GET_CAPABILITY)?;
    w.append_u32(capability)
        .append_u32(property)
        .append_u32(count);
    w.finish()
}

/// `tpm2_get_tpm_pt` / `tpm2_probe`: one `TPM_PT_*` property.
pub fn get_tpm_pt(buf: &mut [u8], property: u32) -> Result<usize, BufError> {
    get_capability(buf, cap::TPM_PROPERTIES, property, 1)
}

/// `tpm2_get_pcr_allocation`: `TPM2_GetCapability(TPM2_CAP_PCRS, 0, 1)`.
pub fn get_pcr_allocation(buf: &mut [u8]) -> Result<usize, BufError> {
    get_capability(buf, cap::PCRS, 0, 1)
}

/// `probe_itpm`'s `cmd_getticks`: a TPM 1.2 `TPM_GetTicks` request, sent
/// (never executed) to find an iTPM whose `TPM_STS_DATA_EXPECT` is wrong.
pub const CMD_GETTICKS: [u8; 10] = [0x00, 0xc1, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0xf1];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::header::Header;
    use proptest::prelude::*;

    #[test]
    fn linux_encodings() {
        let mut b = [0u8; 64];
        let n = startup(&mut b, StartupType::Clear).unwrap();
        assert_eq!(&b[..n], &[0x80, 1, 0, 0, 0, 12, 0, 0, 1, 0x44, 0, 0]);
        let n = shutdown(&mut b, StartupType::State).unwrap();
        assert_eq!(&b[..n], &[0x80, 1, 0, 0, 0, 12, 0, 0, 1, 0x45, 0, 1]);
        let n = self_test(&mut b, true).unwrap();
        assert_eq!(&b[..n], &[0x80, 1, 0, 0, 0, 11, 0, 0, 1, 0x43, 1]);
        let n = get_random(&mut b, 32).unwrap();
        assert_eq!(&b[..n], &[0x80, 1, 0, 0, 0, 12, 0, 0, 1, 0x7b, 0, 32]);
        // tpm2_probe: GetCapability(TPM_PROPERTIES, TOTAL_COMMANDS, 1).
        let n = get_tpm_pt(&mut b, pt::TOTAL_COMMANDS).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0x80, 1, 0, 0, 0, 22, 0, 0, 1, 0x7a, 0, 0, 0, 6, 0, 0, 1, 0x29, 0, 0, 0, 1
            ]
        );
        let n = get_pcr_allocation(&mut b).unwrap();
        assert_eq!(&b[10..n], &[0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 1]);
        // PCR_Read of PCR 10 in SHA-256: count 1, alg, select size 3, bitmap.
        let n = pcr_read(&mut b, 10, Alg::SHA256).unwrap();
        assert_eq!(&b[10..n], &[0, 0, 0, 1, 0, 0x0b, 3, 0, 0x04, 0]);
        assert_eq!(pcr_select(0), [1, 0, 0]);
        assert_eq!(pcr_select(23), [0, 0, 0x80]);
        assert_eq!(pcr_select(24), [0, 0, 0]);
        assert_eq!(
            Header::parse(&CMD_GETTICKS).unwrap().code,
            cc::TPM1_GET_TICKS
        );
    }

    #[test]
    fn pcr_extend_layout() {
        let mut b = [0u8; 128];
        let d = [
            Digest::new(Alg::SHA1, &[0x11; 20]),
            Digest::new(Alg::SHA256, &[0x22; 32]),
        ];
        let n = pcr_extend(&mut b, 7, &d, &[20, 32]).unwrap();
        let h = Header::parse(&b).unwrap();
        assert_eq!(h.tag, st::SESSIONS);
        assert_eq!(h.code, cc::PCR_EXTEND);
        assert_eq!(h.length as usize, n);
        assert_eq!(n, 10 + 4 + EMPTY_AUTH_SIZE + 4 + (2 + 20) + (2 + 32));
        assert_eq!(&b[10..14], &[0, 0, 0, 7]);
        // Empty auth: size 9, TPM2_RS_PW, nonce 0, attrs 0, hmac 0.
        assert_eq!(&b[14..27], &[0, 0, 0, 9, 0x40, 0, 0, 9, 0, 0, 0, 0, 0]);
        assert_eq!(&b[27..31], &[0, 0, 0, 2]);
        assert_eq!(&b[31..33], &[0, 4]);
        assert_eq!(&b[33..53], &[0x11; 20]);
        assert_eq!(&b[53..55], &[0, 0x0b]);
        let mut small = [0u8; 40];
        assert!(matches!(
            pcr_extend(&mut small, 7, &d, &[20, 32]),
            Err(BufError::Overflow { need: 87, have: 40 })
        ));
    }

    proptest! {
        #[test]
        fn pcr_select_has_one_bit_below_24(pcr in 0u32..24) {
            let s = pcr_select(pcr);
            let bits: u32 = s.iter().map(|b| b.count_ones()).sum();
            prop_assert_eq!(bits, 1);
            prop_assert_eq!(s[(pcr / 8) as usize] >> (pcr % 8), 1);
        }

        #[test]
        fn get_capability_fields(cap: u32, prop: u32, count: u32) {
            let mut b = [0u8; 22];
            let n = get_capability(&mut b, cap, prop, count).unwrap();
            prop_assert_eq!(n, 22);
            prop_assert_eq!(&b[10..14], &cap.to_be_bytes()[..]);
            prop_assert_eq!(&b[14..18], &prop.to_be_bytes()[..]);
            prop_assert_eq!(&b[18..22], &count.to_be_bytes()[..]);
        }
    }
}
