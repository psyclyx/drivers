//! The admin queue descriptor (Linux `include/linux/net/intel/libie/adminq.h`
//! `struct libie_aq_desc`; the format i40e, ice, iavf and idpf share): 32
//! little-endian bytes, the same for a command the driver posts on the send
//! queue (ATQ), its write-back, and an event firmware posts on the receive
//! queue (ARQ).
//!
//! ```text
//!  0  flags       u16   DD CMP ERR VFE .. LB RD VFC BUF SI EI FE
//!  2  opcode      u16
//!  4  datalen     u16   indirect buffer length
//!  6  retval      u16   firmware return code (low byte: `enum libie_aq_err`)
//!  8  cookie_high u32   opaque, echoed (the mailbox carries the VF opcode here)
//! 12  cookie_low  u32
//! 16  params      [u8; 16]  command specific; an indirect command's
//!                           buffer address is params[8..16] (high, low)
//! ```
//!
//! A *direct* command carries everything in the parameters; an *indirect*
//! one points at a buffer (`BUF`, and `LB` past 512 bytes). Firmware writes
//! the completion back over the command descriptor (`DD`, `CMP`, `ERR`, the
//! return value and any response parameters).

use hw::bitfield;

/// Bytes per descriptor (`sizeof(struct libie_aq_desc)`).
pub const DESC_SIZE: usize = 32;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 5;
/// Byte offset of the parameters in a descriptor.
pub const PARAMS: usize = 16;
/// `LIBIE_AQ_LG_BUF` (`I40E_AQ_LARGE_BUF`): a buffer longer than this is
/// "large" (`LB`).
pub const LG_BUF: u16 = 512;
/// `LIBIE_AQ_MAX_BUF_LEN` (`I40E_MAX_AQ_BUF_SIZE`, `ICE_AQ_MAX_BUF_LEN`).
pub const MAX_BUF_LEN: u16 = 4096;

bitfield! {
    /// Descriptor flags (`LIBIE_AQ_FLAG_*`).
    pub struct AqFlags(u16) {
        /// Descriptor done (`DD`).
        DD: [0],
        /// Command complete (`CMP`).
        CMP: [1],
        /// Completed with an error (`ERR`).
        ERR: [2],
        /// VF error (`VFE`).
        VFE: [3],
        /// Large buffer (`LB`): more than 512 bytes.
        LB: [9],
        /// The buffer carries data to firmware (`RD`).
        RD: [10],
        /// VF command (`VFC`).
        VFC: [11],
        /// The descriptor has a buffer (`BUF`).
        BUF: [12],
        /// Silence: no interrupt or event on completion (`SI`).
        SI: [13],
        /// Interrupt on error (`EI`).
        EI: [14],
        /// Flush on error (`FE`).
        FE: [15],
    }
}

/// Firmware return codes (`enum libie_aq_err`). Both drivers strip
/// `retval` to its low byte before comparing (`i40e_asq_send_command()`,
/// `ice_sq_send_cmd()`: "strip off FW internal code").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AqRc {
    /// `LIBIE_AQ_RC_OK`.
    Ok,
    /// `EPERM`: operation not permitted.
    Eperm,
    /// `ENOENT`: no such element.
    Enoent,
    /// `ESRCH`: bad opcode.
    Esrch,
    /// `EIO`: I/O error.
    Eio,
    /// `EAGAIN`: try again.
    Eagain,
    /// `ENOMEM`: the buffer is too small (`datalen` says how big).
    Enomem,
    /// `EACCES`: permission denied.
    Eacces,
    /// `EBUSY`: the resource is held.
    Ebusy,
    /// `EEXIST`: already exists.
    Eexist,
    /// `EINVAL`: invalid argument.
    Einval,
    /// `ENOSPC`: no space left.
    Enospc,
    /// `ENOSYS`: not implemented.
    Enosys,
    /// `EMODE`: not allowed in the current mode.
    Emode,
    /// `ENOSEC`: missing security manifest.
    Enosec,
    /// `EBADSIG`: bad RSA signature.
    Ebadsig,
    /// `ESVN`: the security revision forbids this package.
    Esvn,
    /// `EBADMAN`: manifest hash mismatch.
    Ebadman,
    /// `EBADBUF`: buffer hash mismatch.
    Ebadbuf,
    /// A code `libie_aq_err` does not name (the low byte).
    Other(u8),
}

impl AqRc {
    /// Decode `retval`'s low byte.
    #[inline]
    #[must_use]
    pub const fn from_retval(retval: u16) -> Self {
        match retval as u8 {
            0 => Self::Ok,
            1 => Self::Eperm,
            2 => Self::Enoent,
            3 => Self::Esrch,
            5 => Self::Eio,
            8 => Self::Eagain,
            9 => Self::Enomem,
            10 => Self::Eacces,
            12 => Self::Ebusy,
            13 => Self::Eexist,
            14 => Self::Einval,
            16 => Self::Enospc,
            17 => Self::Enosys,
            21 => Self::Emode,
            24 => Self::Enosec,
            25 => Self::Ebadsig,
            26 => Self::Esvn,
            27 => Self::Ebadman,
            28 => Self::Ebadbuf,
            n => Self::Other(n),
        }
    }

    /// The low byte firmware writes for this code.
    #[inline]
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::Ok => 0,
            Self::Eperm => 1,
            Self::Enoent => 2,
            Self::Esrch => 3,
            Self::Eio => 5,
            Self::Eagain => 8,
            Self::Enomem => 9,
            Self::Eacces => 10,
            Self::Ebusy => 12,
            Self::Eexist => 13,
            Self::Einval => 14,
            Self::Enospc => 16,
            Self::Enosys => 17,
            Self::Emode => 21,
            Self::Enosec => 24,
            Self::Ebadsig => 25,
            Self::Esvn => 26,
            Self::Ebadman => 27,
            Self::Ebadbuf => 28,
            Self::Other(n) => n,
        }
    }

    /// `libie_aq_str()`'s name (`"unknown"` for [`Other`](Self::Other)).
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Ok => "LIBIE_AQ_RC_OK",
            Self::Eperm => "LIBIE_AQ_RC_EPERM",
            Self::Enoent => "LIBIE_AQ_RC_ENOENT",
            Self::Esrch => "LIBIE_AQ_RC_ESRCH",
            Self::Eio => "LIBIE_AQ_RC_EIO",
            Self::Eagain => "LIBIE_AQ_RC_EAGAIN",
            Self::Enomem => "LIBIE_AQ_RC_ENOMEM",
            Self::Eacces => "LIBIE_AQ_RC_EACCES",
            Self::Ebusy => "LIBIE_AQ_RC_EBUSY",
            Self::Eexist => "LIBIE_AQ_RC_EEXIST",
            Self::Einval => "LIBIE_AQ_RC_EINVAL",
            Self::Enospc => "LIBIE_AQ_RC_ENOSPC",
            Self::Enosys => "LIBIE_AQ_RC_ENOSYS",
            Self::Emode => "LIBIE_AQ_RC_EMODE",
            Self::Enosec => "LIBIE_AQ_RC_ENOSEC",
            Self::Ebadsig => "LIBIE_AQ_RC_EBADSIG",
            Self::Esvn => "LIBIE_AQ_RC_ESVN",
            Self::Ebadman => "LIBIE_AQ_RC_EBADMAN",
            Self::Ebadbuf => "LIBIE_AQ_RC_EBADBUF",
            Self::Other(_) => "unknown",
        }
    }
}

impl core::fmt::Display for AqRc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Other(n) => write!(f, "firmware code {n}"),
            _ => f.write_str(self.name()),
        }
    }
}

/// One admin queue descriptor, decoded (`struct libie_aq_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Desc {
    /// Flags.
    pub flags: AqFlags,
    /// Opcode.
    pub opcode: u16,
    /// Length of the indirect buffer.
    pub datalen: u16,
    /// Firmware's return value.
    pub retval: u16,
    /// Opaque, high half (the mailbox carries the VF opcode here).
    pub cookie_high: u32,
    /// Opaque, low half.
    pub cookie_low: u32,
    /// Command parameters (`params.raw`).
    pub params: [u8; 16],
}

impl Desc {
    /// A direct command (`i40e_fill_default_direct_cmd_desc()`,
    /// `ice_fill_dflt_direct_cmd_desc()`): zeroed, the opcode, `SI`.
    #[inline]
    #[must_use]
    pub const fn direct(opcode: u16) -> Self {
        Self {
            flags: AqFlags(1 << 13),
            opcode,
            datalen: 0,
            retval: 0,
            cookie_high: 0,
            cookie_low: 0,
            params: [0; 16],
        }
    }

    /// A direct command with `BUF` (and `LB` past 512 bytes) and `datalen`
    /// for an indirect buffer of `len` bytes, the address left for the
    /// queue to fill (the pattern of every indirect `i40e_aq_*()`); `rd`
    /// when the buffer carries data to firmware.
    #[inline]
    #[must_use]
    pub const fn indirect(opcode: u16, len: u16, rd: bool) -> Self {
        let mut d = Self::direct(opcode);
        d.flags.0 |= 1 << 12;
        if len > LG_BUF {
            d.flags.0 |= 1 << 9;
        }
        if rd {
            d.flags.0 |= 1 << 10;
        }
        d.datalen = len;
        d
    }

    /// The same descriptor with `RD`: the buffer carries data to firmware.
    #[inline]
    #[must_use]
    pub const fn reads_buffer(mut self) -> Self {
        self.flags = self.flags.with(AqFlags::RD, 1);
        self
    }

    /// The firmware return code (`sq_last_status`, `asq_last_status`).
    #[inline]
    #[must_use]
    pub const fn rc(&self) -> AqRc {
        AqRc::from_retval(self.retval)
    }

    /// Encode to the 32 wire bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[0..2].copy_from_slice(&self.flags.0.to_le_bytes());
        b[2..4].copy_from_slice(&self.opcode.to_le_bytes());
        b[4..6].copy_from_slice(&self.datalen.to_le_bytes());
        b[6..8].copy_from_slice(&self.retval.to_le_bytes());
        b[8..12].copy_from_slice(&self.cookie_high.to_le_bytes());
        b[12..16].copy_from_slice(&self.cookie_low.to_le_bytes());
        b[16..32].copy_from_slice(&self.params);
        b
    }

    /// Decode 32 wire bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let mut params = [0u8; 16];
        params.copy_from_slice(&b[16..32]);
        Self {
            flags: AqFlags(u16::from_le_bytes([b[0], b[1]])),
            opcode: u16::from_le_bytes([b[2], b[3]]),
            datalen: u16::from_le_bytes([b[4], b[5]]),
            retval: u16::from_le_bytes([b[6], b[7]]),
            cookie_high: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            cookie_low: u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
            params,
        }
    }

    /// Parameter byte `i`.
    #[inline]
    #[must_use]
    pub const fn p8(&self, i: usize) -> u8 {
        self.params[i]
    }
    /// The little-endian parameter `u16` at byte `i`.
    #[inline]
    #[must_use]
    pub const fn p16(&self, i: usize) -> u16 {
        u16::from_le_bytes([self.params[i], self.params[i + 1]])
    }
    /// The little-endian parameter `u32` at byte `i`.
    #[inline]
    #[must_use]
    pub const fn p32(&self, i: usize) -> u32 {
        u32::from_le_bytes([
            self.params[i],
            self.params[i + 1],
            self.params[i + 2],
            self.params[i + 3],
        ])
    }
    /// Set parameter byte `i`.
    #[inline]
    #[must_use]
    pub const fn with_p8(mut self, i: usize, v: u8) -> Self {
        self.params[i] = v;
        self
    }
    /// Set the little-endian parameter `u16` at byte `i`.
    #[inline]
    #[must_use]
    pub const fn with_p16(mut self, i: usize, v: u16) -> Self {
        let b = v.to_le_bytes();
        self.params[i] = b[0];
        self.params[i + 1] = b[1];
        self
    }
    /// Set the little-endian parameter `u32` at byte `i`.
    #[inline]
    #[must_use]
    pub const fn with_p32(mut self, i: usize, v: u32) -> Self {
        let b = v.to_le_bytes();
        self.params[i] = b[0];
        self.params[i + 1] = b[1];
        self.params[i + 2] = b[2];
        self.params[i + 3] = b[3];
        self
    }
    /// The indirect buffer address (`params.generic.addr_high/low`).
    #[inline]
    #[must_use]
    pub const fn addr(&self) -> u64 {
        ((self.p32(8) as u64) << 32) | self.p32(12) as u64
    }
    /// Set the indirect buffer address.
    #[inline]
    #[must_use]
    pub const fn with_addr(self, addr: u64) -> Self {
        self.with_p32(8, (addr >> 32) as u32)
            .with_p32(12, addr as u32)
    }
    /// Point the descriptor at a buffer of `len` bytes at `addr`: `BUF`,
    /// `LB` above 512 bytes, `datalen`, the address (`ice_sq_send_cmd()`,
    /// `i40e_asq_send_command_atomic_exec()`). Flags already set stay set.
    #[inline]
    #[must_use]
    pub const fn with_buffer(mut self, addr: u64, len: u16) -> Self {
        self.flags = self.flags.with(AqFlags::BUF, 1);
        if len > LG_BUF {
            self.flags = self.flags.with(AqFlags::LB, 1);
        }
        self.datalen = len;
        self.with_addr(addr)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_libie_aq_desc() {
        let d = Desc::indirect(0x0200, 1024, false)
            .with_p16(0, 0x1234)
            .with_addr(0x1122_3344_5566_7788);
        let b = d.encode();
        assert_eq!(&b[0..2], &(0x2000u16 | 0x1000 | 0x200).to_le_bytes());
        assert_eq!(&b[2..4], &[0x00, 0x02]);
        assert_eq!(&b[4..6], &1024u16.to_le_bytes());
        assert_eq!(&b[16..18], &[0x34, 0x12]);
        assert_eq!(&b[24..28], &0x1122_3344u32.to_le_bytes());
        assert_eq!(&b[28..32], &0x5566_7788u32.to_le_bytes());
        assert_eq!(Desc::decode(&b).addr(), 0x1122_3344_5566_7788);
        assert!(!Desc::indirect(1, 512, true).flags.is_set(AqFlags::LB));
        assert!(Desc::indirect(1, 513, true).flags.is_set(AqFlags::RD));
        let get_ver = Desc::direct(0x0001).encode();
        assert_eq!(&get_ver[0..4], &[0x00, 0x20, 0x01, 0x00]);
        let caps = Desc::direct(0x000B).with_buffer(0x1_2345_6000, 4096);
        assert!(caps.flags.is_set(AqFlags::BUF) && caps.flags.is_set(AqFlags::LB));
        assert_eq!(
            (caps.p32(8), caps.p32(12), caps.addr()),
            (1, 0x2345_6000, 0x1_2345_6000)
        );
        let small = Desc::direct(0x0200).with_buffer(0x1000, 512);
        assert!(!small.flags.is_set(AqFlags::LB));
    }

    #[test]
    fn return_codes_strip_the_firmware_byte() {
        assert_eq!(AqRc::from_retval(0x1200), AqRc::Ok);
        assert_eq!(AqRc::from_retval(0x0009), AqRc::Enomem);
        assert_eq!(AqRc::from_retval(0x0C), AqRc::Ebusy);
        assert_eq!(std::format!("{}", AqRc::Esrch), "LIBIE_AQ_RC_ESRCH");
        assert_eq!(std::format!("{}", AqRc::Other(99)), "firmware code 99");
    }

    proptest! {
        #[test]
        fn descriptors_round_trip(raw in prop::array::uniform32(any::<u8>())) {
            prop_assert_eq!(Desc::decode(&raw).encode(), raw);
        }

        #[test]
        fn decoded_descriptors_round_trip(flags: u16, opcode: u16, datalen: u16, retval: u16, ch: u32, cl: u32, params: [u8; 16]) {
            let d = Desc { flags: AqFlags(flags), opcode, datalen, retval, cookie_high: ch, cookie_low: cl, params };
            prop_assert_eq!(Desc::decode(&d.encode()), d);
        }

        #[test]
        fn return_codes_round_trip(code: u8, high: u8) {
            prop_assert_eq!(AqRc::from_retval(u16::from(code)).code(), code);
            prop_assert_eq!(AqRc::from_retval(u16::from(high) << 8 | u16::from(code)).code(), code);
        }
    }
}
