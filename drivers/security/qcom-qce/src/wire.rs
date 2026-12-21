//! QCE wire constants, block formatting and result dump decoding.
//! linux: drivers/crypto/msm/{qce50.h,qce50.c,qcrypto.c}.
use crate::{
    Fault, Invalid, Result,
    regs::{CRYPTO_ERROR_MASK, CRYPTO_LITTLE_ENDIAN_MASK},
};
use hw::ByteSource;
/// CE burst size in bytes.
pub const BURST: usize = 64;
/// Largest data descriptor, linux: SPS_MAX_PKT_SIZE.
pub const MAX_PACKET: u16 = 32 * 1024 - 64;
/// Maximum width of a paired BAM data address.
pub const LIMIT: u64 = dma::bam::LIMIT;
/// Result block of 26 big-endian dwords plus burst padding.
pub const RESULT_BYTES: usize = 128;
/// DMA workspace alignment.
pub const ALIGNMENT: u64 = 64;
// One cache line separates commands, transfer buffers and writebacks.
pub(crate) const UNLOCK: usize = 20 * BURST;
pub(crate) const NULL: usize = UNLOCK + BURST;
pub(crate) const ZERO: usize = NULL + 2 * BURST;
pub(crate) const PAD: usize = ZERO + BURST;
pub(crate) const RESULT: usize = PAD + BURST;
pub(crate) const NULL_PAD: usize = RESULT + RESULT_BYTES;
pub(crate) const NULL_RESULT: usize = NULL_PAD + BURST;
/// Required DMA workspace excluding associated data.
pub const WORKSPACE: usize = NULL_RESULT + RESULT_BYTES;
/// Address of the first BAM pipe in the selected pair.
pub const fn pipes(pair: u8) -> Option<[u8; 2]> {
    if pair < 16 {
        Some([pair * 2, pair * 2 + 1])
    } else {
        None
    }
}
/// Eight beats, burst interrupts masked, pipe and byte order.
/// linux: qce_init_ce_cfg_val.
pub const fn config(pair: u8, little: bool) -> Option<u32> {
    if pipes(pair).is_none() {
        return None;
    }
    Some(
        (7 << 17) | 0xe | ((pair as u32) << 5) | if little { CRYPTO_LITTLE_ENDIAN_MASK } else { 0 },
    )
}
/// Formatted CCM associated data byte count. The cipher start
/// register has sixteen bits. Include prefix and AES padding.
pub const fn associated(n: usize) -> Option<u16> {
    if n == 0 {
        return Some(0);
    }
    if n > 65535 {
        return None;
    }
    let bytes = (n + (if n < 0xff00 { 2 } else { 6 }) + 15) & !15;
    if bytes > 65535 {
        None
    } else {
        Some(bytes as u16)
    }
}
/// Bytes needed for private command, result, padding and formatted
/// CCM associated data. Two separate mapped areas prevent aliasing
/// device reads with device writes.
pub const fn workspace(aad: usize) -> Option<usize> {
    match associated(aad) {
        Some(bytes) => Some(WORKSPACE + 2 * stride(bytes)),
        None => None,
    }
}
pub(crate) const fn stride(n: u16) -> usize {
    ((n as usize) + BURST - 1) & !(BURST - 1)
}
/// Encoded CCM associated data length. Returns the used prefix and
/// the number of bytes to send, followed by the unpadded data.
pub const fn prefix(len: u16) -> ([u8; 6], usize) {
    let [high, low] = len.to_be_bytes();
    if len == 0 {
        ([0; 6], 0)
    } else if len < 0xff00 {
        ([high, low, 0, 0, 0, 0], 2)
    } else {
        ([0xff, 0xfe, 0, 0, high, low], 6)
    }
}
/// CCM blocks in network byte order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blocks {
    /// Initial CBC-MAC input.
    pub b0: [u8; 16],
    /// Counter for tag masking.
    pub a0: [u8; 16],
    /// First data counter.
    pub a1: [u8; 16],
}
/// Format standard CCM with a seven through thirteen byte nonce.
/// linux: qccrypto_set_aead_ccm_nonce and _ce_setup_cipher.
pub fn ccm(nonce: &[u8], tag: u8, aad: bool, bytes: u32) -> Result<Blocks> {
    if !(7..=13).contains(&nonce.len()) {
        return Err(Invalid::Iv.into());
    }
    if !(4..=16).contains(&tag) || tag & 1 != 0 {
        return Err(Invalid::Tag.into());
    }
    let length = 15 - nonce.len();
    if u128::from(bytes) >= 1_u128 << (length * 8) {
        return Err(Invalid::Length.into());
    }
    let mut a0 = [0; 16];
    a0[0] = (length - 1) as u8;
    a0[1..=nonce.len()].copy_from_slice(nonce);
    let mut a1 = a0;
    a1[15] = 1;
    let mut b0 = a0;
    b0[0] |= ((tag - 2) << 2) | if aad { 0x40 } else { 0 };
    b0[16 - length..].copy_from_slice(&u64::from(bytes).to_be_bytes()[8 - length..]);
    Ok(Blocks { b0, a0, a1 })
}
/// CPU copy of the relevant result fields. No debug formatting.
/// For a partial hash, retain the digest and both counter words.
/// For authenticated decryption never use data after any error.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Report {
    digest: [u8; 32],
    length: u8,
    /// Authentication byte-count words in register order.
    pub byte_count: [u32; 2],
    /// Encryption counter or chaining value.
    pub iv: [u8; 16],
    /// Primary completion status.
    pub status: u32,
    /// Additional engine status.
    pub detail: u32,
}
impl Report {
    /// Valid digest, truncated generated tag or intermediate hash state.
    pub fn digest(&self) -> &[u8] {
        &self.digest[..usize::from(self.length)]
    }
    /// Decode the big-endian result dump at a validated offset. The caller
    /// checks MAC status in the location appropriate for the revision.
    pub fn parse(src: &(impl ByteSource + ?Sized), at: usize, digest: u8) -> Result<Self> {
        if digest > 32 || src.len().saturating_sub(at) < RESULT_BYTES {
            return Err(Invalid::Length.into());
        }
        let word = |off| u32::from_be_bytes(src.array_at(at + off));
        let status = word(96);
        let detail = word(100);
        if status & CRYPTO_ERROR_MASK != 0 {
            return Err(Fault::Engine { status, detail }.into());
        }
        let mut bytes = [0; 32];
        src.read_into(at, &mut bytes[..usize::from(digest)]);
        Ok(Self {
            digest: bytes,
            length: digest,
            byte_count: [word(64), word(68)],
            iv: src.array_at(at + 80),
            status,
            detail,
        })
    }
}
