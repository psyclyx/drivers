//! Objects, sessions and policies: what it takes to seal a secret to PCRs
//! and get it back (TPM 2.0 Part 3 §12, §11, §23; Linux
//! `security/keys/trusted-keys/trusted_tpm2.c`: `tpm2_seal_cmd`,
//! `tpm2_load_cmd`, `tpm2_unseal_cmd`, and `drivers/char/tpm/
//! tpm2-sessions.c`: `tpm2_create_primary`, `tpm2_start_auth_session`).
//!
//! Encoders and decoders like those in [`cmd`](super::cmd) and
//! [`resp`](super::resp). A secret travels in the clear between the
//! processor and the TPM: nothing here encrypts a parameter.

use super::alg::Alg;
use super::buf::{BufError, CmdWriter, RespReader};
use super::cmd::{PCR_SELECT_MIN, PLATFORM_PCR, RH_NULL, append_empty_auth};
use super::header::{HEADER_SIZE, cc, st};

/// `TPM2_RH_OWNER`: the storage hierarchy, whose seed survives a reset.
pub const RH_OWNER: u32 = 0x4000_0001;
/// The digest size of SHA-256, the name and policy algorithm used here.
pub const POLICY_SIZE: usize = 32;
/// `MAX_SYM_DATA`: the most bytes one sealed object holds.
pub const MAX_SEALED: usize = 128;
/// A `TPM2B_PRIVATE` of a sealed object fits in this.
pub const MAX_PRIVATE: usize = 256;
/// A `TPM2B_PUBLIC` of a sealed object fits in this.
pub const MAX_PUBLIC: usize = 128;

/// `TPMA_OBJECT` bits (Linux `TPM2_OA_*`).
pub mod oa {
    /// `fixedTPM`.
    pub const FIXED_TPM: u32 = 1 << 1;
    /// `fixedParent`.
    pub const FIXED_PARENT: u32 = 1 << 4;
    /// `sensitiveDataOrigin`.
    pub const SENSITIVE_DATA_ORIGIN: u32 = 1 << 5;
    /// `userWithAuth`.
    pub const USER_WITH_AUTH: u32 = 1 << 6;
    /// `noDA`: a wrong authorization does not count towards the lockout.
    pub const NO_DA: u32 = 1 << 10;
    /// `restricted`.
    pub const RESTRICTED: u32 = 1 << 16;
    /// `decrypt`.
    pub const DECRYPT: u32 = 1 << 17;
}
/// The attributes of the storage key that [`create_primary`] makes.
pub const STORAGE_KEY: u32 = oa::FIXED_TPM
    | oa::FIXED_PARENT
    | oa::SENSITIVE_DATA_ORIGIN
    | oa::USER_WITH_AUTH
    | oa::NO_DA
    | oa::RESTRICTED
    | oa::DECRYPT;
/// The attributes of an object that only its policy opens: without
/// `userWithAuth` no password does.
pub const SEALED_OBJECT: u32 = oa::FIXED_TPM | oa::FIXED_PARENT | oa::NO_DA;

/// `TPM2_ECC_NIST_P256`.
const NIST_P256: u16 = 0x0003;
/// `AES_KEYBITS`.
const AES_BITS: u16 = 128;

/// `TPM2_SE_*`: what a session is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum SessionType {
    /// `TPM2_SE_POLICY`.
    Policy = 1,
    /// `TPM2_SE_TRIAL`: computes a policy digest and authorizes nothing.
    Trial = 3,
}

/// Several PCRs below [`PLATFORM_PCR`] as the bitmap of a selection.
/// Bits from 24 on are dropped.
#[inline]
#[must_use]
pub const fn pcr_mask(pcrs: u32) -> [u8; PCR_SELECT_MIN as usize] {
    let b = pcrs.to_le_bytes();
    [b[0], b[1], b[2]]
}

/// `tpm2_create_primary`: `TPM2_CreatePrimary` of an ECC P-256 storage key
/// (AES-128-CFB, SHA-256) with the template Linux uses, in `hierarchy`
/// with an empty authorization. The same seed gives the same key, so
/// nobody has to store it.
pub fn create_primary(buf: &mut [u8], hierarchy: u32) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::SESSIONS, cc::CREATE_PRIMARY)?;
    w.append_handle(hierarchy);
    append_empty_auth(&mut w);
    // inSensitive: no password, no data.
    w.append_u16(4).append_u16(0).append_u16(0);
    // inPublic: 10 bytes head, 12 parameters, 2 * (2 + 32) point.
    w.append_u16(10 + 12 + 68)
        .append_u16(Alg::ECC.0)
        .append_u16(Alg::SHA256.0)
        .append_u32(STORAGE_KEY)
        .append_u16(0)
        .append_u16(Alg::AES.0)
        .append_u16(AES_BITS)
        .append_u16(Alg::CFB.0)
        .append_u16(Alg::NULL.0)
        .append_u16(NIST_P256)
        .append_u16(Alg::NULL.0);
    for _ in 0..2 {
        w.append_u16(32).append(&[0; 32]);
    }
    // outsideInfo, creationPCR.
    w.append_u16(0).append_u32(0);
    w.finish()
}

/// `tpm2_seal_cmd`: `TPM2_Create` of a sealed object below `parent` that
/// only `policy` opens.
pub fn seal(
    buf: &mut [u8],
    parent: u32,
    secret: &[u8],
    policy: &[u8; POLICY_SIZE],
) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::SESSIONS, cc::CREATE)?;
    w.append_handle(parent);
    append_empty_auth(&mut w);
    let n = secret.len() as u16;
    w.append_u16(4 + n)
        .append_u16(0)
        .append_u16(n)
        .append(secret);
    w.append_u16(10 + POLICY_SIZE as u16 + 4)
        .append_u16(Alg::KEYEDHASH.0)
        .append_u16(Alg::SHA256.0)
        .append_u32(SEALED_OBJECT)
        .append_u16(POLICY_SIZE as u16)
        .append(policy)
        .append_u16(Alg::NULL.0)
        .append_u16(0);
    w.append_u16(0).append_u32(0);
    w.finish()
}

/// `tpm2_load_cmd`: `TPM2_Load(parent, private, public)`. Both parts
/// without their lengths.
pub fn load(buf: &mut [u8], parent: u32, private: &[u8], public: &[u8]) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::SESSIONS, cc::LOAD)?;
    w.append_handle(parent);
    append_empty_auth(&mut w);
    w.append_u16(private.len() as u16).append(private);
    w.append_u16(public.len() as u16).append(public);
    w.finish()
}

/// `tpm2_unseal_cmd`: `TPM2_Unseal(item)` authorized by a policy session,
/// which ends with the command if it succeeds.
pub fn unseal(buf: &mut [u8], item: u32, session: u32) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::SESSIONS, cc::UNSEAL)?;
    w.append_handle(item);
    w.append_u32(9)
        .append_u32(session)
        .append_u16(0)
        .append_u8(0)
        .append_u16(0);
    w.finish()
}

/// `tpm2_start_auth_session`, unsalted and unbound:
/// `TPM2_StartAuthSession` for a policy with SHA-256.
pub fn start_session(
    buf: &mut [u8],
    kind: SessionType,
    nonce: &[u8; 16],
) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::START_AUTH_SESS)?;
    w.append_handle(RH_NULL).append_handle(RH_NULL);
    w.append_u16(16)
        .append(nonce)
        .append_u16(0)
        .append_u8(kind as u8)
        .append_u16(Alg::NULL.0)
        .append_u16(Alg::SHA256.0);
    w.finish()
}

/// `TPM2_PolicyPCR`: the PCRs in the mask `pcrs` of `bank` have to be what
/// `digest` is the hash of, or what they are now if it is `None`.
pub fn policy_pcr(
    buf: &mut [u8],
    session: u32,
    digest: Option<&[u8; POLICY_SIZE]>,
    bank: Alg,
    pcrs: u32,
) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::POLICY_PCR)?;
    w.append_handle(session);
    match digest {
        Some(d) => w.append_u16(POLICY_SIZE as u16).append(d),
        None => w.append_u16(0),
    };
    w.append_u32(1)
        .append_u16(bank.0)
        .append_u8(PCR_SELECT_MIN)
        .append(&pcr_mask(pcrs));
    w.finish()
}

/// `TPM2_PolicyGetDigest`.
pub fn policy_digest(buf: &mut [u8], session: u32) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::POLICY_GET_DIGEST)?;
    w.append_handle(session);
    w.finish()
}

/// `tpm2_flush_context`: forget a transient object or a session.
pub fn flush(buf: &mut [u8], handle: u32) -> Result<usize, BufError> {
    let mut w = CmdWriter::new(buf, st::NO_SESSIONS, cc::FLUSH_CONTEXT)?;
    w.append_u32(handle);
    w.finish()
}

/// `TPM2_PCR_Reset`. Of the PCRs below [`PLATFORM_PCR`], locality 0 may
/// only reset 16 and 23.
pub fn pcr_reset(buf: &mut [u8], pcr: u32) -> Result<usize, BufError> {
    debug_assert!(pcr < PLATFORM_PCR);
    let mut w = CmdWriter::new(buf, st::SESSIONS, cc::PCR_RESET)?;
    w.append_handle(pcr);
    append_empty_auth(&mut w);
    w.finish()
}

/// The handle that [`create_primary`], [`load`] and [`start_session`]
/// answer with.
pub fn handle(resp: &[u8]) -> Result<u32, BufError> {
    RespReader::at(resp, HEADER_SIZE).u32()
}

fn sized<'a>(r: &mut RespReader<'a>) -> Result<&'a [u8], BufError> {
    let n = usize::from(r.u16()?);
    r.bytes(n)
}

/// The answer to [`seal`]: the private and the public part, to store
/// anywhere. Without their lengths, as [`load`] takes them.
pub fn sealed(resp: &[u8]) -> Result<(&[u8], &[u8]), BufError> {
    let mut r = RespReader::at(resp, HEADER_SIZE);
    r.u32()?;
    Ok((sized(&mut r)?, sized(&mut r)?))
}

/// The answer to [`unseal`]: the secret.
pub fn unsealed(resp: &[u8]) -> Result<&[u8], BufError> {
    let mut r = RespReader::at(resp, HEADER_SIZE);
    r.u32()?;
    sized(&mut r)
}

/// The answer to [`policy_digest`].
pub fn digest(resp: &[u8]) -> Result<[u8; POLICY_SIZE], BufError> {
    let d = sized(&mut RespReader::at(resp, HEADER_SIZE))?;
    d.try_into().map_err(|_| BufError::Truncated {
        at: HEADER_SIZE + 2,
        len: resp.len(),
    })
}
