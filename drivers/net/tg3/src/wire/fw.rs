//! The firmware images `tg3.c` downloads into the chip's on-chip MIPS
//! CPUs (`struct tg3_firmware_hdr`, `tg3_request_firmware()`,
//! `tg3_fw_data_len()`, and where `tg3_load_firmware_cpu()` puts the
//! words), as a pure codec over the caller's bytes.
//!
//! An image is a 12-byte big-endian header (`version`, `base_addr`, `len`)
//! followed by the text and data to load contiguously. `len` is "the
//! complete length of the bss" (end of bss minus start of text), so it is
//! at least the payload; `base_addr` is the CPU's view of the load
//! address, whose low 16 bits are the offset into the CPU's scratch
//! memory, and is where the CPU starts. Linux's fragmented format (the
//! 57766 EEE patch, `len == 0xffffffff`) is not decoded.
//!
//! The images themselves (`tigon/tg3.bin`, `tigon/tg3_tso.bin`,
//! `tigon/tg3_tso5.bin`) are Broadcom's and the caller's: this crate never
//! contains one.

use crate::regs::{cpu, sram};

/// `TG3_FW_HDR_LEN`.
pub const HDR_LEN: usize = 12;

/// `struct tg3_firmware_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Header {
    /// `version` (unused by the load).
    pub version: u32,
    /// `base_addr`: the CPU address of the first word, and its start PC.
    pub base_addr: u32,
    /// `len`: text, data and bss, in bytes (`tp->fw_len`).
    pub len: u32,
}

impl Header {
    /// The header's 12 big-endian bytes.
    #[must_use]
    pub const fn encode(&self) -> [u8; HDR_LEN] {
        let v = self.version.to_be_bytes();
        let b = self.base_addr.to_be_bytes();
        let l = self.len.to_be_bytes();
        [
            v[0], v[1], v[2], v[3], b[0], b[1], b[2], b[3], l[0], l[1], l[2], l[3],
        ]
    }

    /// The header at the start of `bytes`, `None` when shorter than one.
    #[must_use]
    pub const fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < HDR_LEN {
            return None;
        }
        Some(Self {
            version: be32(bytes, 0),
            base_addr: be32(bytes, 4),
            len: be32(bytes, 8),
        })
    }

    /// The offset into the CPU's scratch memory the image loads at
    /// (`be32_to_cpu(fw_hdr->base_addr) & 0xffff`).
    #[inline]
    #[must_use]
    pub const fn scratch_offset(&self) -> u32 {
        self.base_addr & 0xffff
    }
}

#[inline(always)]
const fn be32(b: &[u8], at: usize) -> u32 {
    u32::from_be_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Which image a chip needs (`tp->fw_needed`, `tg3_get_invariants()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Need {
    /// `FIRMWARE_TG3`: the 5701 A0 fix, loaded into both CPUs, the RX CPU
    /// started (`tg3_load_5701_a0_firmware_fix()`). Without it the chip
    /// is not opened.
    Fix5701A0,
    /// `FIRMWARE_TG3TSO`: TSO on the TX CPU (5703, 5704). Without it the
    /// chip runs without TSO.
    Tso,
    /// `FIRMWARE_TG3TSO5`: TSO on the RX CPU, from the start of the MBUF
    /// pool in NIC SRAM (5705).
    Tso5705,
}

impl Need {
    /// The file Linux requests (`request_firmware()`), for the caller's loader.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Need::Fix5701A0 => "tigon/tg3.bin",
            Need::Tso => "tigon/tg3_tso.bin",
            Need::Tso5705 => "tigon/tg3_tso5.bin",
        }
    }
}

/// One CPU an image is written to, and where.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target {
    /// `RX_CPU_BASE` or `TX_CPU_BASE`.
    pub cpu_base: u32,
    /// Where its scratch memory starts: an indirect register address
    /// (`tg3_write_indirect_reg32()`), or on the 5705 a NIC SRAM offset
    /// (`tg3_write_mem()`).
    pub scratch_base: u32,
    /// Bytes `tg3_load_firmware_cpu()` clears before the load.
    pub scratch_size: u32,
    /// The scratch is NIC SRAM (written through the memory window).
    pub sram: bool,
}

impl Target {
    /// The RX CPU's scratch.
    pub const RX: Self = Self {
        cpu_base: cpu::RX_CPU_BASE,
        scratch_base: cpu::RX_SCRATCH_BASE,
        scratch_size: cpu::RX_SCRATCH_SIZE,
        sram: false,
    };
    /// The TX CPU's scratch.
    pub const TX: Self = Self {
        cpu_base: cpu::TX_CPU_BASE,
        scratch_base: cpu::TX_SCRATCH_BASE,
        scratch_size: cpu::TX_SCRATCH_SIZE,
        sram: false,
    };
    /// The 5705's RX CPU running from the MBUF pool: "cpu_scratch_size =
    /// tp->fw_len" (`tg3_load_tso_firmware()`).
    #[must_use]
    pub const fn rx_5705(fw_len: u32) -> Self {
        Self {
            cpu_base: cpu::RX_CPU_BASE,
            scratch_base: sram::MBUF_POOL_BASE5705,
            scratch_size: fw_len,
            sram: true,
        }
    }
}

/// The targets of `need`, in Linux's load order, and the CPU started
/// (its PC set to `base_addr`).
#[must_use]
pub const fn targets(need: Need, fw_len: u32) -> ([Option<Target>; 2], u32) {
    match need {
        Need::Fix5701A0 => ([Some(Target::RX), Some(Target::TX)], cpu::RX_CPU_BASE),
        Need::Tso => ([Some(Target::TX), None], cpu::TX_CPU_BASE),
        Need::Tso5705 => ([Some(Target::rx_5705(fw_len)), None], cpu::RX_CPU_BASE),
    }
}

/// Why an image was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwError {
    /// Shorter than its header.
    Short,
    /// `tg3_request_firmware()`: "bogus length": `len` below the payload.
    BogusLength {
        /// The header's `len`.
        len: u32,
        /// The payload bytes.
        data: u32,
    },
    /// The payload runs past the scratch memory it loads into (Linux
    /// would write the registers beyond it), or on the 5705 leaves no
    /// MBUF pool.
    TooBig {
        /// Bytes from the scratch base to the end of the image.
        need: u32,
        /// Bytes the scratch (or pool) has.
        have: u32,
    },
}

/// A validated image over the caller's bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image<'a> {
    /// The header.
    pub hdr: Header,
    data: &'a [u8],
}

impl<'a> Image<'a> {
    /// `tg3_request_firmware()`'s check, and that every word lands inside
    /// the scratch memory of each target of `need` (and, on the 5705,
    /// that an MBUF pool remains: [`mbuf_pool_5705`]).
    pub const fn parse(bytes: &'a [u8], need: Need) -> Result<Self, FwError> {
        let Some(hdr) = Header::decode(bytes) else {
            return Err(FwError::Short);
        };
        let (_, data) = bytes.split_at(HDR_LEN);
        let size = data.len() as u64;
        if (hdr.len as u64) < size {
            return Err(FwError::BogusLength {
                len: hdr.len,
                data: data.len() as u32,
            });
        }
        let img = Self { hdr, data };
        if matches!(need, Need::Tso5705) && hdr.len > MAX_FW_LEN_5705 {
            return Err(FwError::TooBig {
                need: hdr.len,
                have: MAX_FW_LEN_5705,
            });
        }
        let end = img.end();
        let (t, _) = targets(need, hdr.len);
        let mut i = 0;
        while i < t.len() {
            if let Some(t) = t[i]
                && end > t.scratch_size as u64
            {
                return Err(FwError::TooBig {
                    need: if end > u32::MAX as u64 {
                        u32::MAX
                    } else {
                        end as u32
                    },
                    have: t.scratch_size,
                });
            }
            i += 1;
        }
        Ok(img)
    }

    /// `tg3_fw_data_len()` for an unfragmented image: payload dwords.
    #[inline]
    #[must_use]
    pub const fn words(&self) -> u32 {
        (self.data.len() / 4) as u32
    }

    /// Payload dword `i` (`be32_to_cpu(fw_data[i])`), `i < words()`.
    #[inline]
    #[must_use]
    pub const fn word(&self, i: u32) -> u32 {
        be32(self.data, i as usize * 4)
    }

    /// Where word `i` goes, relative to the scratch base.
    #[inline]
    #[must_use]
    pub const fn word_offset(&self, i: u32) -> u32 {
        self.hdr.scratch_offset() + i * 4
    }

    /// Bytes from the scratch base past the last word.
    #[inline]
    #[must_use]
    pub const fn end(&self) -> u64 {
        self.hdr.scratch_offset() as u64 + self.words() as u64 * 4
    }
}

/// The 5705's MBUF pool size less the space `tg3_reset_hw()` keeps back.
const POOL_SLACK_5705: u32 = 0xa00;

/// The largest `fw_len` a 5705 leaves a pool for.
pub const MAX_FW_LEN_5705: u32 = sram::MBUF_POOL_SIZE5705 - POOL_SLACK_5705 - 0x80;

/// `tg3_reset_hw()` on a 5705 with TSO firmware: the MBUF pool starts
/// after the firmware rounded to 128 bytes, `(BUFMGR_MB_POOL_ADDR,
/// BUFMGR_MB_POOL_SIZE)`. `fw_len <= MAX_FW_LEN_5705` ([`Image::parse`]).
#[must_use]
pub const fn mbuf_pool_5705(fw_len: u32) -> (u32, u32) {
    let rounded = (fw_len + (0x80 - 1)) & !(0x80 - 1);
    (
        sram::MBUF_POOL_BASE5705 + rounded,
        sram::MBUF_POOL_SIZE5705 - rounded - POOL_SLACK_5705,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn image(base: u32, len: u32, words: &[u32]) -> Vec<u8> {
        let mut v = Header {
            version: 0x0001_0002,
            base_addr: base,
            len,
        }
        .encode()
        .to_vec();
        for w in words {
            v.extend_from_slice(&w.to_be_bytes());
        }
        v
    }

    #[test]
    fn linux_layouts() {
        // tg3_tso.bin-shaped: text at 0x08000000, bss past the payload.
        let b = image(0x0800_0000, 0x40, &[1, 2, 3]);
        let i = Image::parse(&b, Need::Tso).unwrap();
        assert_eq!(i.words(), 3);
        assert_eq!(i.word(2), 3);
        assert_eq!(i.word_offset(2), 8);
        assert_eq!(
            targets(Need::Fix5701A0, 0).0,
            [Some(Target::RX), Some(Target::TX)]
        );
        // "bogus length"
        let b = image(0, 4, &[1, 2]);
        assert_eq!(
            Image::parse(&b, Need::Tso),
            Err(FwError::BogusLength { len: 4, data: 8 })
        );
        assert_eq!(Image::parse(&b[..5], Need::Tso), Err(FwError::Short));
        // Past the 16 KiB scratch.
        let b = image(0x0800_3ffc, 8, &[1, 2]);
        assert!(matches!(
            Image::parse(&b, Need::Tso),
            Err(FwError::TooBig { need: 0x4004, .. })
        ));
        // The 5705 pool.
        assert_eq!(mbuf_pool_5705(0x1001), (0x11080, 0xe000 - 0x1080 - 0xa00));
        assert_eq!(Need::Tso5705.name(), "tigon/tg3_tso5.bin");
    }

    proptest! {
        /// The header round-trips; parse accepts exactly a `len` covering
        /// the payload and words that fit the target.
        #[test]
        fn parse_is_tg3_request_firmware(
            base: u32, len in 0u32..0x10000,
            words in proptest::collection::vec(any::<u32>(), 0..64),
        ) {
            let b = image(base, len, &words);
            prop_assert_eq!(Header::decode(&b), Some(Header { version: 0x0001_0002, base_addr: base, len }));
            let data = words.len() as u32 * 4;
            match Image::parse(&b, Need::Tso) {
                Ok(i) => {
                    prop_assert!(len >= data);
                    prop_assert_eq!(i.words() as usize, words.len());
                    for (n, w) in words.iter().enumerate() {
                        prop_assert_eq!(i.word(n as u32), *w);
                        prop_assert!(i.word_offset(n as u32) + 4 <= cpu::TX_SCRATCH_SIZE);
                    }
                }
                Err(FwError::BogusLength { .. }) => prop_assert!(len < data),
                Err(FwError::TooBig { .. }) => {
                    prop_assert!(u64::from(base & 0xffff) + u64::from(data) > u64::from(cpu::TX_SCRATCH_SIZE));
                }
                Err(FwError::Short) => prop_assert!(false),
            }
        }

        /// The 5705 pool starts after the firmware and ends where Linux's does.
        #[test]
        fn mbuf_pool_follows_the_firmware(len in 0u32..=MAX_FW_LEN_5705) {
            let (addr, size) = mbuf_pool_5705(len);
            prop_assert!(addr >= sram::MBUF_POOL_BASE5705 + len);
            prop_assert_eq!(addr % 0x80, 0);
            prop_assert_eq!(addr + size + 0xa00, sram::MBUF_POOL_BASE5705 + sram::MBUF_POOL_SIZE5705);
        }
    }
}
