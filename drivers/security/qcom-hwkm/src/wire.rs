//! Storage command packets. linux: hwkm_serialize.h, hwkm.c and
//! crypto-qti-hwkm.c. Header length excludes the KDF context and
//! includes a trailing zero word even with CRC checking disabled.
use crate::{Invalid, Result};
use qcom_ice::Binding;
/// Maximum paired slots before the reserved staging area.
pub const MAX_SLOTS: u8 = 65;
/// Bytes in an imported wrapped key.
pub const WRAPPED_BYTES: usize = 68;
/// Bytes in a software derivation result.
pub const SECRET_BYTES: usize = 32;
pub(crate) const GP_KEYSLOT: u8 = 140;
pub(crate) const RAW_SECRET_KEYSLOT: u8 = 141;
pub(crate) const TPKEY_SLOT: u8 = 0x92;
const MASTER_TPKEY_SLOT: u8 = 10;
/// Already empty is a successful eviction.
pub const SLOT_EMPTY_ERROR: u32 = 0x1000;
/// A borrowed key blob in the short or software-prefixed storage
/// format. No debug representation or retained copy.
pub struct Wrapped<'a> {
    pub(crate) blob: &'a [u8; WRAPPED_BYTES],
    pub(crate) prefix: Option<&'a [u8; SECRET_BYTES]>,
}
impl<'a> Wrapped<'a> {
    /// Validate the exact length and trailing alignment byte before I/O.
    /// linux: qti_handle_key_unwrap_import, crypto_qti_program_key.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (prefix, tail) = match bytes.len() {
            WRAPPED_BYTES => (None, bytes),
            n if n == WRAPPED_BYTES + SECRET_BYTES => {
                let (head, tail) = bytes.split_at(SECRET_BYTES);
                (Some(head.try_into().map_err(|_| Invalid::Blob)?), tail)
            }
            _ => return Err(Invalid::Blob.into()),
        };
        if tail[WRAPPED_BYTES - 1] != 0 {
            return Err(Invalid::Blob.into());
        }
        let blob = tail.try_into().map_err(|_| Invalid::Blob)?;
        Ok(Self { blob, prefix })
    }
    /// The format carries a software secret separately from the wrapped part.
    pub const fn prefixed(&self) -> bool {
        self.prefix.is_some()
    }
}
/// Map a host keyslot to the first half of its 512-bit XTS pair.
/// linux: KEYMANAGER_ICE_MAP_SLOT.
pub const fn physical(logical: u8) -> Option<u8> {
    if logical < MAX_SLOTS {
        Some(10 + 2 * logical)
    } else {
        None
    }
}
/// ICE CFGE, capability and one-hot data unit mask.
pub const fn config(b: Binding) -> Option<u32> {
    if physical(b.slot).is_none() || !b.size_mask.is_power_of_two() {
        return None;
    }
    Some(0x8000_0000 | ((b.capability as u32) << 8) | (b.size_mask as u32))
}
/// One 32-bit group of bank permissions. Grant the host's storage
/// pairs and the three storage service slots only.
pub const fn access(slots: u8, bank: usize) -> u32 {
    if bank >= 5 || slots > MAX_SLOTS {
        return 0;
    }
    let start = bank * 32;
    let end = 10 + 2 * slots as usize;
    let count = end.saturating_sub(start);
    let through = if count >= 32 {
        u32::MAX
    } else {
        (1 << count) - 1
    };
    let pairs = if bank == 0 { through & !0x3ff } else { through };
    let service = if bank == 4 {
        (1 << 12) | (1 << 13) | (1 << 18)
    } else {
        0
    };
    pairs | service
}
/// Encoded operation of a storage transaction.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Derive an ICE or software child.
    Derive = 1,
    /// Import a wrapped object.
    Unwrap = 4,
    /// Erase one or two slots.
    Clear = 5,
    /// Read the software-only derived value.
    ReadSoftware = 6,
    /// Broadcast the transport key.
    Transport = 7,
}
/// Direction and length in hwkm_operation_info.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Operation code.
    pub op: Operation,
    /// First descriptor.
    pub dest: u8,
    /// Second descriptor.
    pub source: u8,
    /// Operation-specific flag.
    pub flag: bool,
    /// Number of additional context words.
    pub context: u8,
    /// Fixed command words.
    pub length: u8,
}
impl Header {
    /// Serialize a valid header, rejecting out-of-range length fields.
    pub const fn pack(self) -> Option<u32> {
        if self.context > 31 || self.length == 0 || self.length > 31 {
            return None;
        }
        Some(
            self.op as u32
                | ((self.dest as u32) << 5)
                | ((self.source as u32) << 13)
                | ((self.flag as u32) << 21)
                | ((self.context as u32) << 22)
                | ((self.length as u32) << 27),
        )
    }
    /// Parse the synchronous storage subset.
    pub const fn parse(raw: u32) -> Option<Self> {
        if raw & 16 != 0 || raw >> 27 == 0 {
            return None;
        }
        let op = match raw & 15 {
            1 => Operation::Derive,
            4 => Operation::Unwrap,
            5 => Operation::Clear,
            6 => Operation::ReadSoftware,
            7 => Operation::Transport,
            _ => return None,
        };
        Some(Self {
            op,
            dest: (raw >> 5) as u8,
            source: (raw >> 13) as u8,
            flag: raw & (1 << 21) != 0,
            context: ((raw >> 22) & 31) as u8,
            length: (raw >> 27) as u8,
        })
    }
}
#[derive(Clone, Copy)]
pub(crate) enum Command<'a> {
    Transport,
    Clear { slot: u8, pair: bool },
    Unwrap(&'a [u8; WRAPPED_BYTES]),
    Inline(u8),
    Software,
    ReadSoftware,
}
// Packed storage policies. Key type 4 (generic), destination 10 (ICE),
// encrypt and decrypt permitted, management by nonsecure software.
// Data keys stay managed. Only the separate software child can be read.
const COMMON: u32 = (10 << 3) | (4 << 13) | (3 << 24);
pub(crate) const INLINE_POLICY: u32 = COMMON | (1 << 9) | (16 << 26);
pub(crate) const SOFTWARE_POLICY: u32 = COMMON | (5 << 26);
const MANAGEMENT: u32 = 2;
const INLINE_CTX: &[u8; 24] = b"inline encryption key\0\0\0";
const SOFTWARE_CTX: &[u8; 16] = b"raw secret\0\0\0\0\0\0";
impl Command<'_> {
    pub(crate) const fn header(self) -> Header {
        let (op, dest, source, flag, context, length) = match self {
            Self::Transport => (Operation::Transport, MASTER_TPKEY_SLOT, 0, false, 0, 2),
            Self::Clear { slot, pair } => (Operation::Clear, slot, 0, pair, 0, 2),
            Self::Unwrap(_) => (Operation::Unwrap, GP_KEYSLOT, TPKEY_SLOT, false, 0, 19),
            Self::Inline(slot) => (Operation::Derive, slot, GP_KEYSLOT, true, 6, 7),
            Self::Software => (
                Operation::Derive,
                RAW_SECRET_KEYSLOT,
                GP_KEYSLOT,
                true,
                4,
                7,
            ),
            Self::ReadSoftware => (Operation::ReadSoftware, RAW_SECRET_KEYSLOT, 0, false, 0, 12),
        };
        Header {
            op,
            dest,
            source,
            flag,
            context,
            length,
        }
    }
    pub(crate) const fn response(self) -> usize {
        if matches!(self, Self::ReadSoftware) {
            12
        } else {
            2
        }
    }
    pub(crate) fn word(self, i: usize) -> u32 {
        if i == 0 {
            return self.header().pack().unwrap_or(0);
        }
        match self {
            Self::Unwrap(bytes) if i <= 17 => {
                let off = (i - 1) * 4;
                u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
            }
            Self::Inline(_) | Self::Software => {
                let (policy, context): (u32, &[u8]) = if matches!(self, Self::Software) {
                    (SOFTWARE_POLICY, SOFTWARE_CTX)
                } else {
                    (INLINE_POLICY, INLINE_CTX)
                };
                match i {
                    1 => policy,
                    2 => MANAGEMENT,
                    // BSVE selects the software context and child policy. The
                    // packed C bitfield places child_key_policy_en at bit 78.
                    3 => 1 << 13,
                    4 => 0,
                    5 => 1 << 14,
                    n if n - 6 < context.len() / 4 => {
                        // reorder_ctx reverses each eight-byte block.
                        let at = ((n - 6) ^ 1) * 4;
                        u32::from_be_bytes([
                            context[at],
                            context[at + 1],
                            context[at + 2],
                            context[at + 3],
                        ])
                    }
                    _ => 0,
                }
            }
            _ => 0,
        }
    }
}
