//! The Admin Queue descriptor (Linux `struct libie_aq_desc`,
//! `include/linux/net/intel/libie/adminq.h`; shared by i40e, ice and
//! iavf): 32 little-endian bytes, the same format for a command the
//! driver posts on the send queue (ATQ), its write-back, and an event
//! firmware posts on the receive queue (ARQ).
//!
//! ```text
//!  0  flags     u16   DD CMP ERR VFE .. LB RD VFC BUF SI EI FE
//!  2  opcode    u16
//!  4  datalen   u16   indirect buffer length
//!  6  retval    u16   firmware return code (low byte: `enum libie_aq_err`)
//!  8  cookie_high u32 opaque, echoed
//! 12  cookie_low  u32
//! 16  params    [u8; 16]   command specific; an indirect command's
//!                          buffer address is params[8..16] (high, low)
//! ```

use hw::bitfield;

/// Bytes in a descriptor.
pub const DESC_SIZE: usize = 32;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 5;
/// `I40E_AQ_LARGE_BUF` / `LIBIE_AQ_LG_BUF`: a buffer longer than this
/// needs `LB`.
pub const LARGE_BUF: u16 = 512;
/// `LIBIE_AQ_MAX_BUF_LEN` / `I40E_MAX_AQ_BUF_SIZE`.
pub const MAX_BUF_LEN: u16 = 4096;

bitfield! {
    /// `LIBIE_AQ_FLAG_*`.
    pub struct Flags(u16) {
        /// Descriptor done (`DD`).
        DD: [0],
        /// Command complete (`CMP`).
        CMP: [1],
        /// Error (`ERR`).
        ERR: [2],
        /// VF error (`VFE`).
        VFE: [3],
        /// Large buffer (`LB`, more than 512 bytes).
        LB: [9],
        /// The buffer carries data to firmware (`RD`).
        RD: [10],
        /// VF command (`VFC`).
        VFC: [11],
        /// The command has an indirect buffer (`BUF`).
        BUF: [12],
        /// Silence: no ARQ event on completion (`SI`).
        SI: [13],
        /// Interrupt on completion (`EI`).
        EI: [14],
        /// Flush on error (`FE`).
        FE: [15],
    }
}

/// Firmware return codes (`enum libie_aq_err`; Linux strips `retval` to
/// its low byte before comparing).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AqRc {
    /// `LIBIE_AQ_RC_OK`.
    Ok,
    /// `EPERM`: not permitted.
    Eperm,
    /// `ENOENT`: no such element.
    Enoent,
    /// `ESRCH`: bad opcode.
    Esrch,
    /// `EIO`.
    Eio,
    /// `EAGAIN`.
    Eagain,
    /// `ENOMEM`: the buffer is too small (`datalen` says how big).
    Enomem,
    /// `EACCES`.
    Eacces,
    /// `EBUSY`: the resource is held.
    Ebusy,
    /// `EEXIST`.
    Eexist,
    /// `EINVAL`.
    Einval,
    /// `ENOSPC`.
    Enospc,
    /// `ENOSYS`: not implemented.
    Enosys,
    /// `EMODE`: not allowed in this mode.
    Emode,
    /// Any other code (the low byte).
    Other(u8),
}

impl AqRc {
    /// Decode `retval` (its low byte, as `i40e_asq_send_command()`
    /// strips the firmware-internal high byte).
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
            Self::Other(n) => n,
        }
    }
}

impl core::fmt::Display for AqRc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // libie_aq_str()
        let s = match self {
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
            Self::Other(n) => return write!(f, "LIBIE_AQ_RC {n}"),
        };
        f.write_str(s)
    }
}

/// One Admin Queue descriptor, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Desc {
    /// `flags`.
    pub flags: Flags,
    /// `opcode`.
    pub opcode: u16,
    /// `datalen`.
    pub datalen: u16,
    /// `retval`.
    pub retval: u16,
    /// `cookie_high`.
    pub cookie_high: u32,
    /// `cookie_low`.
    pub cookie_low: u32,
    /// `params.raw`.
    pub params: [u8; 16],
}

impl Desc {
    /// `i40e_fill_default_direct_cmd_desc()`: zeroed, the opcode, `SI`.
    #[inline]
    #[must_use]
    pub const fn direct(opcode: u16) -> Self {
        Self {
            flags: Flags(1 << 13),
            opcode,
            datalen: 0,
            retval: 0,
            cookie_high: 0,
            cookie_low: 0,
            params: [0; 16],
        }
    }

    /// A direct command with `BUF` (and `LB` past 512 bytes) for an
    /// indirect buffer of `len` bytes (the pattern of every indirect
    /// `i40e_aq_*()`); `rd` when the buffer carries data to firmware.
    #[inline]
    #[must_use]
    pub const fn indirect(opcode: u16, len: u16, rd: bool) -> Self {
        let mut d = Self::direct(opcode);
        d.flags.0 |= 1 << 12;
        if len > LARGE_BUF {
            d.flags.0 |= 1 << 9;
        }
        if rd {
            d.flags.0 |= 1 << 10;
        }
        d.datalen = len;
        d
    }

    /// The firmware return code.
    #[inline]
    #[must_use]
    pub const fn rc(&self) -> AqRc {
        AqRc::from_retval(self.retval)
    }

    /// Encode to the wire.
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

    /// Decode from the wire.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let mut params = [0u8; 16];
        params.copy_from_slice(&b[16..32]);
        Self {
            flags: Flags(u16::from_le_bytes([b[0], b[1]])),
            opcode: u16::from_le_bytes([b[2], b[3]]),
            datalen: u16::from_le_bytes([b[4], b[5]]),
            retval: u16::from_le_bytes([b[6], b[7]]),
            cookie_high: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            cookie_low: u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
            params,
        }
    }

    /// The parameter byte at `off`.
    #[inline]
    #[must_use]
    pub const fn p8(&self, off: usize) -> u8 {
        self.params[off]
    }
    /// The little-endian parameter word at `off`.
    #[inline]
    #[must_use]
    pub const fn p16(&self, off: usize) -> u16 {
        u16::from_le_bytes([self.params[off], self.params[off + 1]])
    }
    /// The little-endian parameter dword at `off`.
    #[inline]
    #[must_use]
    pub const fn p32(&self, off: usize) -> u32 {
        u32::from_le_bytes([
            self.params[off],
            self.params[off + 1],
            self.params[off + 2],
            self.params[off + 3],
        ])
    }
    /// Set the parameter byte at `off`.
    #[inline]
    #[must_use]
    pub const fn with8(mut self, off: usize, v: u8) -> Self {
        self.params[off] = v;
        self
    }
    /// Set the little-endian parameter word at `off`.
    #[inline]
    #[must_use]
    pub const fn with16(mut self, off: usize, v: u16) -> Self {
        let b = v.to_le_bytes();
        self.params[off] = b[0];
        self.params[off + 1] = b[1];
        self
    }
    /// Set the little-endian parameter dword at `off`.
    #[inline]
    #[must_use]
    pub const fn with32(mut self, off: usize, v: u32) -> Self {
        let b = v.to_le_bytes();
        self.params[off] = b[0];
        self.params[off + 1] = b[1];
        self.params[off + 2] = b[2];
        self.params[off + 3] = b[3];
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
        self.with32(8, (addr >> 32) as u32).with32(12, addr as u32)
    }
}

/// Admin Queue opcodes this driver issues or receives
/// (`enum i40e_admin_queue_opc`).
pub mod opc {
    /// `get_version` (direct).
    pub const GET_VERSION: u16 = 0x0001;
    /// `driver_version` (indirect).
    pub const DRIVER_VERSION: u16 = 0x0002;
    /// `queue_shutdown` (direct).
    pub const QUEUE_SHUTDOWN: u16 = 0x0003;
    /// `request_resource` (direct).
    pub const REQUEST_RESOURCE: u16 = 0x0008;
    /// `release_resource` (direct).
    pub const RELEASE_RESOURCE: u16 = 0x0009;
    /// `list_func_capabilities` (indirect).
    pub const LIST_FUNC_CAPABILITIES: u16 = 0x000A;
    /// `list_dev_capabilities` (indirect).
    pub const LIST_DEV_CAPABILITIES: u16 = 0x000B;
    /// `mac_address_read` (indirect).
    pub const MAC_ADDRESS_READ: u16 = 0x0107;
    /// `clear_pxe_mode` (direct).
    pub const CLEAR_PXE_MODE: u16 = 0x0110;
    /// `get_switch_config` (indirect).
    pub const GET_SWITCH_CONFIG: u16 = 0x0200;
    /// `set_switch_config` (direct).
    pub const SET_SWITCH_CONFIG: u16 = 0x0205;
    /// `add_vsi` (indirect).
    pub const ADD_VSI: u16 = 0x0210;
    /// `update_vsi_parameters` (indirect).
    pub const UPDATE_VSI_PARAMETERS: u16 = 0x0211;
    /// `get_vsi_parameters` (indirect).
    pub const GET_VSI_PARAMETERS: u16 = 0x0212;
    /// `rx_ctl_reg_read` (direct).
    pub const RX_CTL_REG_READ: u16 = 0x0206;
    /// `rx_ctl_reg_write` (direct).
    pub const RX_CTL_REG_WRITE: u16 = 0x0207;
    /// `add_macvlan` (indirect).
    pub const ADD_MACVLAN: u16 = 0x0250;
    /// `remove_macvlan` (indirect).
    pub const REMOVE_MACVLAN: u16 = 0x0251;
    /// `set_vsi_promiscuous_modes` (direct).
    pub const SET_VSI_PROMISCUOUS_MODES: u16 = 0x0254;
    /// `set_rss_key` (indirect).
    pub const SET_RSS_KEY: u16 = 0x0B02;
    /// `set_rss_lut` (indirect).
    pub const SET_RSS_LUT: u16 = 0x0B03;
    /// `get_link_status` (direct; also the link event on the ARQ).
    pub const GET_LINK_STATUS: u16 = 0x0607;
    /// `set_phy_int_mask` (direct).
    pub const SET_PHY_INT_MASK: u16 = 0x0613;
    /// `nvm_read` (indirect).
    pub const NVM_READ: u16 = 0x0701;
    /// `send_msg_to_pf` (ARQ: a VF mailbox message).
    pub const SEND_MSG_TO_PF: u16 = 0x0801;
    /// `lldp_update_mib` (ARQ).
    pub const LLDP_UPDATE_MIB: u16 = 0x0A01;
    /// `event_lan_overflow` (ARQ).
    pub const EVENT_LAN_OVERFLOW: u16 = 0x1001;
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_libie_aq_desc() {
        let d = Desc::indirect(opc::GET_SWITCH_CONFIG, 1024, false)
            .with16(0, 0x1234)
            .with_addr(0x1122_3344_5566_7788);
        let b = d.encode();
        assert_eq!(&b[0..2], &(0x2000u16 | 0x1000 | 0x200).to_le_bytes());
        assert_eq!(&b[2..4], &[0x00, 0x02]);
        assert_eq!(&b[4..6], &1024u16.to_le_bytes());
        assert_eq!(&b[16..18], &[0x34, 0x12]);
        assert_eq!(&b[24..28], &0x1122_3344u32.to_le_bytes());
        assert_eq!(&b[28..32], &0x5566_7788u32.to_le_bytes());
        assert_eq!(Desc::decode(&b).addr(), 0x1122_3344_5566_7788);
        assert!(!Desc::indirect(1, 512, true).flags.is_set(Flags::LB));
        assert!(Desc::indirect(1, 513, true).flags.is_set(Flags::RD));
    }

    #[test]
    fn return_codes_strip_the_firmware_byte() {
        assert_eq!(AqRc::from_retval(0x1200), AqRc::Ok);
        assert_eq!(AqRc::from_retval(0x0009), AqRc::Enomem);
        assert_eq!(AqRc::from_retval(0x0C), AqRc::Ebusy);
        assert_eq!(std::format!("{}", AqRc::Esrch), "LIBIE_AQ_RC_ESRCH");
    }

    proptest! {
        #[test]
        fn descriptors_round_trip(raw in prop::array::uniform32(any::<u8>())) {
            prop_assert_eq!(Desc::decode(&raw).encode(), raw);
        }

        #[test]
        fn return_codes_round_trip(b in any::<u8>()) {
            prop_assert_eq!(AqRc::from_retval(u16::from(b)).code(), b);
        }
    }
}
