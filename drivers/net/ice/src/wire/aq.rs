//! The control queue descriptor (Linux `include/linux/net/intel/libie/adminq.h`
//! `struct libie_aq_desc`, the format i40e, ice and idpf share) and the
//! command opcodes ice uses (`ice_adminq_cmd.h` `enum ice_adminq_opc`).
//!
//! A descriptor is 32 bytes: flags, opcode, data length, return value, a
//! 64-bit cookie and 16 bytes of command parameters. A *direct* command
//! carries everything in the parameters; an *indirect* one points at a
//! buffer (`BUF`, and `LB` past 512 bytes) whose address sits in the last
//! eight parameter bytes. Firmware writes the completion back over the
//! command descriptor (`DD`, `CMP`, `ERR`, the return value and any
//! response parameters); events arrive on the receive queue in the same
//! format.

use hw::bitfield;

/// Bytes per descriptor (`sizeof(struct libie_aq_desc)`).
pub const DESC_SIZE: usize = 32;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 5;
/// `LIBIE_AQ_LG_BUF`: a buffer above this is "large" (`LB`).
pub const LG_BUF: usize = 512;
/// `ICE_AQ_MAX_BUF_LEN` / `LIBIE_AQ_MAX_BUF_LEN`.
pub const MAX_BUF_LEN: usize = 4096;
/// Byte offset of the parameters in a descriptor.
pub const PARAMS: usize = 16;

bitfield! {
    /// Descriptor flags (`LIBIE_AQ_FLAG_*`).
    pub struct AqFlags(u16) {
        /// Descriptor done (`LIBIE_AQ_FLAG_DD`).
        DD: [0],
        /// Command completed (`CMP`).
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
        /// Don't interrupt on completion (`SI`).
        SI: [13],
        /// Interrupt on error (`EI`).
        EI: [14],
        /// Flush on error (`FE`).
        FE: [15],
    }
}

/// Command opcodes (`enum ice_adminq_opc`, `enum libie_adminq_opc`).
pub mod opc {
    /// Get firmware and API versions (direct).
    pub const GET_VER: u16 = 0x0001;
    /// Send the driver version (indirect).
    pub const DRIVER_VER: u16 = 0x0002;
    /// Queue shutdown (direct).
    pub const Q_SHUTDOWN: u16 = 0x0003;
    /// Request resource ownership (direct).
    pub const REQ_RES: u16 = 0x0008;
    /// Release resource ownership (direct).
    pub const RELEASE_RES: u16 = 0x0009;
    /// List function capabilities (indirect).
    pub const LIST_FUNC_CAPS: u16 = 0x000A;
    /// List device capabilities (indirect).
    pub const LIST_DEV_CAPS: u16 = 0x000B;
    /// Set port parameters (direct).
    pub const SET_PORT_PARAMS: u16 = 0x0203;
    /// Set VLAN mode parameters (indirect).
    pub const SET_VLAN_MODE: u16 = 0x020C;
    /// Get VLAN mode parameters (indirect).
    pub const GET_VLAN_MODE: u16 = 0x020D;
    /// Add (or update) switch recipes (indirect).
    pub const ADD_RECIPE: u16 = 0x0290;
    /// Get switch recipes (indirect).
    pub const GET_RECIPE: u16 = 0x0292;
    /// Read the station addresses (indirect).
    pub const MANAGE_MAC_READ: u16 = 0x0107;
    /// Leave PXE mode (direct).
    pub const CLEAR_PXE_MODE: u16 = 0x0110;
    /// Get the switch configuration (indirect).
    pub const GET_SW_CFG: u16 = 0x0200;
    /// Add a VSI (indirect).
    pub const ADD_VSI: u16 = 0x0210;
    /// Update a VSI (indirect).
    pub const UPDATE_VSI: u16 = 0x0211;
    /// Free a VSI (indirect).
    pub const FREE_VSI: u16 = 0x0213;
    /// Add switch rules (indirect).
    pub const ADD_SW_RULES: u16 = 0x02A0;
    /// Remove switch rules (indirect).
    pub const REMOVE_SW_RULES: u16 = 0x02A2;
    /// Clear the PF's configuration (direct).
    pub const CLEAR_PF_CFG: u16 = 0x02A4;
    /// Get the default Tx scheduler topology (indirect).
    pub const GET_DFLT_TOPO: u16 = 0x0400;
    /// Add scheduler elements (indirect).
    pub const ADD_SCHED_ELEMS: u16 = 0x0401;
    /// Delete scheduler elements (indirect).
    pub const DELETE_SCHED_ELEMS: u16 = 0x040F;
    /// Query the scheduler resources of this PF (indirect).
    pub const QUERY_SCHED_RES: u16 = 0x0412;
    /// Get PHY capabilities (indirect).
    pub const GET_PHY_CAPS: u16 = 0x0600;
    /// Set PHY configuration (indirect).
    pub const SET_PHY_CFG: u16 = 0x0601;
    /// Set MAC configuration (direct).
    pub const SET_MAC_CFG: u16 = 0x0603;
    /// Restart autonegotiation (direct).
    pub const RESTART_AN: u16 = 0x0605;
    /// Get link status (also the link status event).
    pub const GET_LINK_STATUS: u16 = 0x0607;
    /// Set the link event mask (direct).
    pub const SET_EVENT_MASK: u16 = 0x0613;
    /// Read the NVM (indirect).
    pub const NVM_READ: u16 = 0x0701;
    /// A message from a VF, on the mailbox.
    pub const MBX_SEND_MSG_TO_PF: u16 = 0x0801;
    /// A message to a VF, on the mailbox.
    pub const MBX_SEND_MSG_TO_VF: u16 = 0x0802;
    /// Set the RSS key (indirect).
    pub const SET_RSS_KEY: u16 = 0x0B02;
    /// Set the RSS lookup table (indirect).
    pub const SET_RSS_LUT: u16 = 0x0B03;
    /// Get the RSS key (indirect).
    pub const GET_RSS_KEY: u16 = 0x0B04;
    /// Get the RSS lookup table (indirect).
    pub const GET_RSS_LUT: u16 = 0x0B05;
    /// Add Tx LAN queues (indirect).
    pub const ADD_TXQS: u16 = 0x0C30;
    /// Disable Tx LAN queues (indirect).
    pub const DIS_TXQS: u16 = 0x0C31;
    /// Download a package buffer (indirect).
    pub const DOWNLOAD_PKG: u16 = 0x0C40;
    /// Upload a package section (indirect).
    pub const UPLOAD_SECTION: u16 = 0x0C41;
    /// Update the package (indirect).
    pub const UPDATE_PKG: u16 = 0x0C42;
    /// Get the package info list (indirect).
    pub const GET_PKG_INFO_LIST: u16 = 0x0C43;
    /// LAN queue overflow event.
    pub const EVENT_LAN_OVERFLOW: u16 = 0x1001;
}

/// Firmware return codes (`enum libie_aq_err`); `ice_sq_send_cmd()`
/// strips the firmware-internal high byte first.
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
    /// `ENOMEM`: out of memory.
    Enomem,
    /// `EACCES`: permission denied.
    Eacces,
    /// `EBUSY`: busy.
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
    /// A code `libie_aq_err` does not name.
    Other(u8),
}

impl AqRc {
    /// From a descriptor's `retval`, masked as `ice_sq_send_cmd()` does
    /// ("strip off FW internal code").
    #[must_use]
    pub const fn from_retval(retval: u16) -> Self {
        match (retval & 0xff) as u8 {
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

    /// The wire value.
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

    /// `libie_aq_str()`'s name.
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

/// One control queue descriptor, decoded (`struct libie_aq_desc`).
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
    /// `ice_fill_dflt_direct_cmd_desc()`: zeroed, the opcode, `SI`.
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

    /// The same descriptor with `RD`: the buffer carries data to firmware.
    #[inline]
    #[must_use]
    pub const fn reads_buffer(mut self) -> Self {
        self.flags = self.flags.with(AqFlags::RD, 1);
        self
    }

    /// Encode to the 32 wire bytes.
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

    /// The return code (`sq_last_status`).
    #[inline]
    #[must_use]
    pub const fn rc(&self) -> AqRc {
        AqRc::from_retval(self.retval)
    }

    /// Parameter byte `i`.
    #[inline]
    #[must_use]
    pub const fn p8(&self, i: usize) -> u8 {
        self.params[i]
    }
    /// Little-endian parameter `u16` at byte `i`.
    #[inline]
    #[must_use]
    pub const fn p16(&self, i: usize) -> u16 {
        u16::from_le_bytes([self.params[i], self.params[i + 1]])
    }
    /// Little-endian parameter `u32` at byte `i`.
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
    /// Set the parameter `u16` at byte `i`.
    #[inline]
    #[must_use]
    pub const fn with_p16(mut self, i: usize, v: u16) -> Self {
        let b = v.to_le_bytes();
        self.params[i] = b[0];
        self.params[i + 1] = b[1];
        self
    }
    /// Set the parameter `u32` at byte `i`.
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
    /// Point the descriptor at a buffer of `len` bytes at `addr`: `BUF`,
    /// `LB` above 512 bytes, `datalen`, the address
    /// (`ice_sq_send_cmd()`).
    #[inline]
    #[must_use]
    pub const fn with_buffer(mut self, addr: u64, len: u16) -> Self {
        self.flags = self.flags.with(AqFlags::BUF, 1);
        if len as usize > LG_BUF {
            self.flags = self.flags.with(AqFlags::LB, 1);
        }
        self.datalen = len;
        self.with_p32(8, (addr >> 32) as u32)
            .with_p32(12, addr as u32)
    }
}

/// `struct libie_aqc_get_ver` (response of [`opc::GET_VER`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Version {
    /// ROM version.
    pub rom_ver: u32,
    /// Firmware build.
    pub fw_build: u32,
    /// Firmware branch.
    pub fw_branch: u8,
    /// Firmware major.
    pub fw_major: u8,
    /// Firmware minor.
    pub fw_minor: u8,
    /// Firmware patch.
    pub fw_patch: u8,
    /// API branch.
    pub api_branch: u8,
    /// API major.
    pub api_major: u8,
    /// API minor.
    pub api_minor: u8,
    /// API patch.
    pub api_patch: u8,
}

impl Version {
    /// From the completed descriptor's parameters.
    #[must_use]
    pub const fn from_desc(d: &Desc) -> Self {
        Self {
            rom_ver: d.p32(0),
            fw_build: d.p32(4),
            fw_branch: d.p8(8),
            fw_major: d.p8(9),
            fw_minor: d.p8(10),
            fw_patch: d.p8(11),
            api_branch: d.p8(12),
            api_major: d.p8(13),
            api_minor: d.p8(14),
            api_patch: d.p8(15),
        }
    }
    /// Into a completion's parameters (models).
    #[must_use]
    pub const fn to_desc(&self, d: Desc) -> Desc {
        d.with_p32(0, self.rom_ver)
            .with_p32(4, self.fw_build)
            .with_p8(8, self.fw_branch)
            .with_p8(9, self.fw_major)
            .with_p8(10, self.fw_minor)
            .with_p8(11, self.fw_patch)
            .with_p8(12, self.api_branch)
            .with_p8(13, self.api_major)
            .with_p8(14, self.api_minor)
            .with_p8(15, self.api_patch)
    }
}

/// What `ice_aq_ver_check()` concludes from the API version firmware
/// reports against the one the driver expects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApiCheck {
    /// Major and minor within two of what is expected.
    Expected,
    /// Same major, minor more than two ahead: "detected a newer version
    /// of the NVM image" (load anyway).
    NewerMinor,
    /// Older than expected: "Please update the NVM image" (load anyway).
    Older,
    /// A newer major version: "the driver for the device stopped" (refuse).
    NewerMajor,
}

/// `ice_aq_ver_check()`.
#[must_use]
pub const fn api_check(major: u8, minor: u8, exp_major: u8, exp_minor: u8) -> ApiCheck {
    if major > exp_major {
        ApiCheck::NewerMajor
    } else if major == exp_major {
        if minor as u16 > exp_minor as u16 + 2 {
            ApiCheck::NewerMinor
        } else if (minor as u16 + 2) < exp_minor as u16 {
            ApiCheck::Older
        } else {
            ApiCheck::Expected
        }
    } else {
        ApiCheck::Older
    }
}

/// Resource ids (`enum libie_aq_res_id`).
pub mod res {
    /// The NVM.
    pub const NVM: u16 = 1;
    /// A software-defined pin.
    pub const SDP: u16 = 2;
    /// The change lock.
    pub const CHNG_LOCK: u16 = 3;
    /// The global configuration lock (package download).
    pub const GLBL_LOCK: u16 = 4;
    /// Read access (`LIBIE_AQC_RES_ACCESS_READ`).
    pub const READ: u16 = 1;
    /// Write access (`LIBIE_AQC_RES_ACCESS_WRITE`).
    pub const WRITE: u16 = 2;
    /// `LIBIE_AQ_RES_GLBL_SUCCESS`: the lock is ours.
    pub const GLBL_SUCCESS: u16 = 0;
    /// `LIBIE_AQ_RES_GLBL_IN_PROG`: another function holds it.
    pub const GLBL_IN_PROG: u16 = 1;
    /// `LIBIE_AQ_RES_GLBL_DONE`: someone already did the work.
    pub const GLBL_DONE: u16 = 2;
}

/// A request-resource command (`ice_aq_req_res()`, `struct libie_aqc_req_res`).
#[must_use]
pub const fn req_res(res_id: u16, access: u16, timeout_ms: u32) -> Desc {
    Desc::direct(opc::REQ_RES)
        .with_p16(0, res_id)
        .with_p16(2, access)
        .with_p32(4, timeout_ms)
}

/// A release-resource command (`ice_aq_release_res()`).
#[must_use]
pub const fn release_res(res_id: u16) -> Desc {
    Desc::direct(opc::RELEASE_RES).with_p16(0, res_id)
}

/// What a request-resource completion says (`ice_aq_req_res()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResGrant {
    /// Ours, to be released within this many ms.
    Granted {
        /// The hold time firmware allows.
        timeout_ms: u32,
    },
    /// Held by another function, which has this many ms left.
    Busy {
        /// The time the current owner may still hold it.
        timeout_ms: u32,
    },
    /// Another function already did the work this lock guards
    /// (`-EALREADY`: global config lock only).
    AlreadyDone,
    /// Firmware refused with this code.
    Refused(AqRc),
}

/// Interpret a request-resource completion (`ice_aq_req_res()`): the
/// global config lock answers in its `status` field, everything else in
/// the return code (`EBUSY` with the owner's remaining time).
#[must_use]
pub const fn res_grant(res_id: u16, d: &Desc) -> ResGrant {
    let rc = d.rc();
    let timeout_ms = d.p32(4);
    if res_id == res::GLBL_LOCK {
        // linux: the status field decides even when retval is set
        return match d.p16(12) {
            res::GLBL_SUCCESS => ResGrant::Granted { timeout_ms },
            res::GLBL_IN_PROG => ResGrant::Busy { timeout_ms },
            res::GLBL_DONE => ResGrant::AlreadyDone,
            _ => ResGrant::Busy { timeout_ms: 0 },
        };
    }
    match rc {
        AqRc::Ok => ResGrant::Granted { timeout_ms },
        AqRc::Ebusy => ResGrant::Busy { timeout_ms },
        rc => ResGrant::Refused(rc),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_libie() {
        let d = Desc::direct(opc::GET_VER);
        let b = d.encode();
        assert_eq!(&b[0..4], &[0x00, 0x20, 0x01, 0x00]);
        let i = Desc::direct(opc::LIST_DEV_CAPS).with_buffer(0x1_2345_6000, 4096);
        assert!(i.flags.is_set(AqFlags::BUF) && i.flags.is_set(AqFlags::LB));
        assert_eq!(i.p32(8), 1);
        assert_eq!(i.p32(12), 0x2345_6000);
        assert_eq!(i.addr(), 0x1_2345_6000);
        let s = Desc::direct(opc::GET_SW_CFG).with_buffer(0x1000, 512);
        assert!(!s.flags.is_set(AqFlags::LB));
    }

    #[test]
    fn api_check_follows_ice_aq_ver_check() {
        assert_eq!(api_check(1, 5, 1, 5), ApiCheck::Expected);
        assert_eq!(api_check(1, 7, 1, 5), ApiCheck::Expected);
        assert_eq!(api_check(1, 8, 1, 5), ApiCheck::NewerMinor);
        assert_eq!(api_check(1, 2, 1, 5), ApiCheck::Older);
        assert_eq!(api_check(1, 3, 1, 5), ApiCheck::Expected);
        assert_eq!(api_check(0, 9, 1, 5), ApiCheck::Older);
        assert_eq!(api_check(2, 0, 1, 5), ApiCheck::NewerMajor);
    }

    #[test]
    fn resource_answers() {
        let ok = Desc::direct(opc::REQ_RES).with_p32(4, 3000);
        assert_eq!(
            res_grant(res::NVM, &ok),
            ResGrant::Granted { timeout_ms: 3000 }
        );
        let busy = Desc { retval: 12, ..ok };
        assert_eq!(
            res_grant(res::NVM, &busy),
            ResGrant::Busy { timeout_ms: 3000 }
        );
        let done = ok.with_p16(12, res::GLBL_DONE);
        assert_eq!(res_grant(res::GLBL_LOCK, &done), ResGrant::AlreadyDone);
        let prog = Desc {
            retval: 5,
            ..ok.with_p16(12, res::GLBL_IN_PROG)
        };
        assert_eq!(
            res_grant(res::GLBL_LOCK, &prog),
            ResGrant::Busy { timeout_ms: 3000 }
        );
    }

    proptest! {
        #[test]
        fn desc_roundtrips(flags: u16, opcode: u16, datalen: u16, retval: u16, ch: u32, cl: u32, params: [u8; 16]) {
            let d = Desc { flags: AqFlags(flags), opcode, datalen, retval, cookie_high: ch, cookie_low: cl, params };
            prop_assert_eq!(Desc::decode(&d.encode()), d);
        }

        #[test]
        fn rc_roundtrips(code: u8) {
            prop_assert_eq!(AqRc::from_retval(u16::from(code)).code(), code);
            prop_assert_eq!(AqRc::from_retval(0xAB00 | u16::from(code)).code(), code);
        }

        #[test]
        fn version_roundtrips(rom: u32, build: u32, b: [u8; 8]) {
            let v = Version { rom_ver: rom, fw_build: build, fw_branch: b[0], fw_major: b[1], fw_minor: b[2], fw_patch: b[3], api_branch: b[4], api_major: b[5], api_minor: b[6], api_patch: b[7] };
            prop_assert_eq!(Version::from_desc(&v.to_desc(Desc::direct(opc::GET_VER))), v);
        }
    }
}
