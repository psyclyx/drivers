//! The HWRM commands this driver sends, as data: each encodes its request
//! body and decodes its response (`include/linux/bnxt/hsi.h`, field
//! offsets from the `struct hwrm_*_input`/`_output` layouts; the fields
//! Linux fills are cited from `bnxt.c`).
//!
//! A [`Command`] knows its request type and length; the channel writes
//! the common header (`hwrm::put_header`) and hands the rest of the
//! buffer to [`Command::encode`]. Responses are read through a
//! [`ByteSource`] positioned at the response header. Only the fields a
//! driver uses are decoded.

use hw::ByteSource;

use super::hwrm::req_type;

/// One HWRM command.
pub trait Command {
    /// `req_type`.
    const REQ_TYPE: u16;
    /// `sizeof(struct hwrm_*_input)` (or the prefix Linux sends).
    const LEN: usize;
    /// The command's bound is the HWRM timeout times this (Linux
    /// `HWRM_RESET_TIMEOUT` for FUNC_RESET is four).
    const TIMEOUT_SCALE: u32 = 1;
    /// Bytes this request sends: [`LEN`](Self::LEN) unless the request
    /// shortens itself for older firmware (FUNC_BACKING_STORE_CFG's
    /// legacy length). At most [`STAGE`](crate::hwrm::STAGE).
    fn req_len(&self) -> usize {
        Self::LEN
    }
    /// What the response says.
    type Output;
    /// Fill the request after its 16-byte header. `req` is [`LEN`](Self::LEN)
    /// bytes ([`req_len`](Self::req_len)) and zeroed.
    fn encode(&self, req: &mut Req<'_>);
    /// Read the response (header included).
    fn decode(resp: &impl ByteSource) -> Self::Output;
}

/// A request body being written: little-endian stores at `hsi.h` offsets.
pub struct Req<'a>(pub &'a mut [u8]);

impl Req<'_> {
    /// Byte at `off`.
    #[inline]
    pub fn u8(&mut self, off: usize, v: u8) {
        self.0[off] = v;
    }
    /// `__le16` at `off`.
    #[inline]
    pub fn u16(&mut self, off: usize, v: u16) {
        self.0[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }
    /// `__le32` at `off`.
    #[inline]
    pub fn u32(&mut self, off: usize, v: u32) {
        self.0[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }
    /// `__le64` at `off`.
    #[inline]
    pub fn u64(&mut self, off: usize, v: u64) {
        self.0[off..off + 8].copy_from_slice(&v.to_le_bytes());
    }
    /// Raw bytes at `off`.
    #[inline]
    pub fn bytes(&mut self, off: usize, v: &[u8]) {
        self.0[off..off + v.len()].copy_from_slice(v);
    }
}

/// `fid` value meaning "this function".
pub const FID_SELF: u16 = 0xffff;
/// `INVALID_HW_RING_ID`.
pub const INVALID_RING: u16 = 0xffff;
/// `INVALID_STATS_CTX_ID`.
pub const INVALID_STAT_CTX: u32 = 0xffff_ffff;

// ---------------------------------------------------------------------
// VER_GET
// ---------------------------------------------------------------------

/// `VER_GET_RESP_DEV_CAPS_CFG_*`.
pub mod dev_caps {
    /// `SHORT_CMD_SUPPORTED`.
    pub const SHORT_CMD_SUPPORTED: u32 = 0x4;
    /// `SHORT_CMD_REQUIRED`.
    pub const SHORT_CMD_REQUIRED: u32 = 0x8;
    /// `KONG_MB_CHNL_SUPPORTED`.
    pub const KONG_MB_CHNL_SUPPORTED: u32 = 0x10;
    /// `TRUSTED_VF_SUPPORTED`.
    pub const TRUSTED_VF_SUPPORTED: u32 = 0x100;
}

/// HWRM_VER_GET (`bnxt_hwrm_ver_get()`): tell the firmware which
/// interface the driver speaks, learn the firmware's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VerGet;

/// What VER_GET reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VerInfo {
    /// HWRM interface major, minor, update.
    pub intf: (u8, u8, u8),
    /// Firmware major, minor, build, patch (the 16-bit fields when the
    /// interface is newer than 1.8.3 and they are set, the 8-bit ones
    /// otherwise).
    pub fw: (u16, u16, u16, u16),
    /// `dev_caps_cfg`.
    pub dev_caps_cfg: u32,
    /// `chip_num`.
    pub chip_num: u16,
    /// `chip_rev`.
    pub chip_rev: u8,
    /// `chip_metal`.
    pub chip_metal: u8,
    /// `max_req_win_len`.
    pub max_req_win_len: u16,
    /// `max_resp_len`.
    pub max_resp_len: u16,
    /// `def_req_timeout` (ms; zero: the driver's default).
    pub def_req_timeout: u16,
    /// `max_ext_req_len`.
    pub max_ext_req_len: u16,
    /// `max_req_timeout` (s; zero: the driver's).
    pub max_req_timeout: u16,
    /// `flags` (`VER_GET_RESP_FLAGS_DEV_NOT_RDY`, ..).
    pub flags: u8,
}

impl VerInfo {
    /// `hwrm_spec_code`: `maj << 16 | min << 8 | upd`.
    #[must_use]
    pub const fn spec_code(&self) -> u32 {
        (self.intf.0 as u32) << 16 | (self.intf.1 as u32) << 8 | self.intf.2 as u32
    }
    /// The firmware wants requests through host memory
    /// (`BNXT_FW_CAP_SHORT_CMD`: supported *and* required).
    #[must_use]
    pub const fn short_cmd(&self) -> bool {
        self.dev_caps_cfg & dev_caps::SHORT_CMD_SUPPORTED != 0
            && self.dev_caps_cfg & dev_caps::SHORT_CMD_REQUIRED != 0
    }
}

impl Command for VerGet {
    const REQ_TYPE: u16 = req_type::VER_GET;
    const LEN: usize = 0x18;
    type Output = VerInfo;
    fn encode(&self, r: &mut Req<'_>) {
        let (maj, min, upd) = super::hwrm::VERSION;
        r.u8(0x10, maj);
        r.u8(0x11, min);
        r.u8(0x12, upd);
    }
    fn decode(s: &impl ByteSource) -> VerInfo {
        let intf = (s.u8_at(0x08), s.u8_at(0x09), s.u8_at(0x0a));
        let spec = (intf.0 as u32) << 16 | (intf.1 as u32) << 8 | intf.2 as u32;
        let fw_maj16 = s.u16_at(0x88);
        let fw = if spec > 0x10803 && fw_maj16 != 0 {
            (fw_maj16, s.u16_at(0x8a), s.u16_at(0x8c), s.u16_at(0x8e))
        } else {
            (
                s.u8_at(0x0c).into(),
                s.u8_at(0x0d).into(),
                s.u8_at(0x0e).into(),
                s.u8_at(0x0f).into(),
            )
        };
        VerInfo {
            intf,
            fw,
            dev_caps_cfg: s.u32_at(0x18),
            chip_num: s.u16_at(0x70),
            chip_rev: s.u8_at(0x72),
            chip_metal: s.u8_at(0x73),
            max_req_win_len: s.u16_at(0x76),
            max_resp_len: s.u16_at(0x78),
            def_req_timeout: s.u16_at(0x7a),
            flags: s.u8_at(0x7c),
            max_ext_req_len: s.u16_at(0xa8),
            max_req_timeout: s.u16_at(0xaa),
        }
    }
}

// ---------------------------------------------------------------------
// FUNC_RESET, FUNC_QCAPS, FUNC_QCFG, FUNC_RESOURCE_QCAPS
// ---------------------------------------------------------------------

/// HWRM_FUNC_RESET with no enables: reset this function's resources
/// (`bnxt_hwrm_func_reset()`, under `HWRM_RESET_TIMEOUT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncReset;

impl Command for FuncReset {
    const REQ_TYPE: u16 = req_type::FUNC_RESET;
    const LEN: usize = 0x18;
    const TIMEOUT_SCALE: u32 = 4;
    type Output = ();
    fn encode(&self, _: &mut Req<'_>) {}
    fn decode(_: &impl ByteSource) {}
}

/// `FUNC_QCAPS_RESP_FLAGS_*` this driver reads.
pub mod qcaps_flags {
    /// `PUSH_MODE_SUPPORTED`.
    pub const PUSH_MODE_SUPPORTED: u32 = 0x1;
    /// `WOL_MAGICPKT_SUPPORTED`.
    pub const WOL_MAGICPKT_SUPPORTED: u32 = 0x20;
    /// `HOT_RESET_CAPABLE`.
    pub const HOT_RESET_CAPABLE: u32 = 0x40_0000;
    /// `ERROR_RECOVERY_CAPABLE`.
    pub const ERROR_RECOVERY_CAPABLE: u32 = 0x80_0000;
    /// `ERR_RECOVER_RELOAD`.
    pub const ERR_RECOVER_RELOAD: u32 = 0x200_0000;
    /// `FLAGS_EXT_TX_COAL_CMPL_CAP`.
    pub const EXT_TX_COAL_CMPL_CAP: u32 = 0x200_0000;
    /// `FLAGS_EXT_HOT_RESET_IF_SUPPORT`.
    pub const EXT_HOT_RESET_IF_SUPPORT: u32 = 0x8;
    /// `ROCE_V1_SUPPORTED`.
    pub const ROCE_V1_SUPPORTED: u32 = 0x8;
    /// `ROCE_V2_SUPPORTED`.
    pub const ROCE_V2_SUPPORTED: u32 = 0x10;
    /// `FLAGS_EXT_BS_V2_SUPPORTED`: backing store through QCAPS_V2/CFG_V2.
    pub const EXT_BS_V2_SUPPORTED: u32 = 0x400_0000;
    /// `FLAGS_EXT2_SW_MAX_RESOURCE_LIMITS_SUPPORTED`.
    pub const EXT2_SW_MAX_RESOURCE_LIMITS: u32 = 0x80_0000;
}

/// HWRM_FUNC_QCAPS for this function (`__bnxt_hwrm_func_qcaps()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncQcaps;

/// What FUNC_QCAPS reported: the function's maxima.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncCaps {
    /// `fid`.
    pub fid: u16,
    /// `port_id`.
    pub port_id: u16,
    /// `flags`.
    pub flags: u32,
    /// `flags_ext`.
    pub flags_ext: u32,
    /// `flags_ext2`.
    pub flags_ext2: u32,
    /// `mac_address`.
    pub mac: [u8; 6],
    /// `max_rsscos_ctx`.
    pub max_rsscos_ctx: u16,
    /// `max_cmpl_rings`.
    pub max_cmpl_rings: u16,
    /// `max_tx_rings`.
    pub max_tx_rings: u16,
    /// `max_rx_rings`.
    pub max_rx_rings: u16,
    /// `max_l2_ctxs`.
    pub max_l2_ctxs: u16,
    /// `max_vnics`.
    pub max_vnics: u16,
    /// `max_stat_ctx`.
    pub max_stat_ctx: u16,
    /// `max_hw_ring_grps` (Linux falls back to `max_tx_rings` when zero).
    pub max_hw_ring_grps: u32,
    /// `max_tso_segs`.
    pub max_tso_segs: u16,
}

impl Command for FuncQcaps {
    const REQ_TYPE: u16 = req_type::FUNC_QCAPS;
    const LEN: usize = 0x18;
    type Output = FuncCaps;
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, FID_SELF);
    }
    fn decode(s: &impl ByteSource) -> FuncCaps {
        let max_tx_rings = s.u16_at(0x1a);
        let grps = s.u32_at(0x48);
        FuncCaps {
            fid: s.u16_at(0x08),
            port_id: s.u16_at(0x0a),
            flags: s.u32_at(0x0c),
            mac: s.array_at(0x10),
            max_rsscos_ctx: s.u16_at(0x16),
            max_cmpl_rings: s.u16_at(0x18),
            max_tx_rings,
            max_rx_rings: s.u16_at(0x1c),
            max_l2_ctxs: s.u16_at(0x1e),
            max_vnics: s.u16_at(0x20),
            max_stat_ctx: s.u16_at(0x26),
            max_hw_ring_grps: if grps == 0 {
                u32::from(max_tx_rings)
            } else {
                grps
            },
            flags_ext: s.u32_at(0x50),
            flags_ext2: s.u32_at(0x58),
            max_tso_segs: s.u16_at(0x6a),
        }
    }
}

/// HWRM_FUNC_QCFG for this function (`bnxt_hwrm_func_qcfg()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncQcfg;

/// What FUNC_QCFG reported: the function's current configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncCfg {
    /// `fid`.
    pub fid: u16,
    /// `port_id`.
    pub port_id: u16,
    /// `vlan`.
    pub vlan: u16,
    /// `flags`.
    pub flags: u16,
    /// `mac_address`.
    pub mac: [u8; 6],
    /// `alloc_cmpl_rings`.
    pub alloc_cmpl_rings: u16,
    /// `alloc_tx_rings`.
    pub alloc_tx_rings: u16,
    /// `alloc_rx_rings`.
    pub alloc_rx_rings: u16,
    /// `alloc_vnics`.
    pub alloc_vnics: u16,
    /// `mru`.
    pub mru: u16,
    /// `max_mtu_configured` (Linux uses `BNXT_MAX_MTU` when zero).
    pub max_mtu_configured: u16,
    /// `l2_doorbell_bar_size_kb`.
    pub l2_doorbell_bar_size_kb: u16,
    /// `legacy_l2_db_size_kb`.
    pub legacy_l2_db_size_kb: u16,
}

impl Command for FuncQcfg {
    const REQ_TYPE: u16 = req_type::FUNC_QCFG;
    const LEN: usize = 0x18;
    type Output = FuncCfg;
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, FID_SELF);
    }
    fn decode(s: &impl ByteSource) -> FuncCfg {
        FuncCfg {
            fid: s.u16_at(0x08),
            port_id: s.u16_at(0x0a),
            vlan: s.u16_at(0x0c),
            flags: s.u16_at(0x0e),
            mac: s.array_at(0x10),
            alloc_cmpl_rings: s.u16_at(0x1a),
            alloc_tx_rings: s.u16_at(0x1c),
            alloc_rx_rings: s.u16_at(0x1e),
            alloc_vnics: s.u16_at(0x22),
            mru: s.u16_at(0x26),
            max_mtu_configured: s.u16_at(0x2e),
            l2_doorbell_bar_size_kb: s.u16_at(0x4c),
            legacy_l2_db_size_kb: s.u16_at(0x54),
        }
    }
}

/// HWRM_FUNC_RESOURCE_QCAPS for this function (`bnxt_hwrm_func_resc_qcaps()`):
/// a firmware that answers has the new resource manager
/// (`BNXT_FW_CAP_NEW_RM`), and rings must be reserved with FUNC_CFG.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncResourceQcaps;

/// A `[min, max]` pair.
pub type Range = (u16, u16);

/// What FUNC_RESOURCE_QCAPS reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ResourceCaps {
    /// `max_msix`.
    pub max_msix: u16,
    /// RSS/COS contexts.
    pub rsscos_ctx: Range,
    /// Completion rings (NQs and CQs on P5).
    pub cmpl_rings: Range,
    /// TX rings.
    pub tx_rings: Range,
    /// RX rings.
    pub rx_rings: Range,
    /// L2 contexts.
    pub l2_ctxs: Range,
    /// VNICs.
    pub vnics: Range,
    /// Statistics contexts.
    pub stat_ctx: Range,
    /// Ring groups.
    pub hw_ring_grps: Range,
}

impl Command for FuncResourceQcaps {
    const REQ_TYPE: u16 = req_type::FUNC_RESOURCE_QCAPS;
    const LEN: usize = 0x18;
    type Output = ResourceCaps;
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, FID_SELF);
    }
    fn decode(s: &impl ByteSource) -> ResourceCaps {
        let p = |o: usize| (s.u16_at(o), s.u16_at(o + 2));
        ResourceCaps {
            max_msix: s.u16_at(0x0a),
            rsscos_ctx: p(0x0e),
            cmpl_rings: p(0x12),
            tx_rings: p(0x16),
            rx_rings: p(0x1a),
            l2_ctxs: p(0x1e),
            vnics: p(0x22),
            stat_ctx: p(0x26),
            hw_ring_grps: p(0x2a),
        }
    }
}

// ---------------------------------------------------------------------
// FUNC_DRV_RGTR / UNRGTR, FUNC_CFG
// ---------------------------------------------------------------------

/// `FUNC_DRV_RGTR_REQ_FLAGS_*`.
pub mod rgtr_flags {
    /// `16BIT_VER_MODE`.
    pub const VER_16BIT_MODE: u32 = 0x4;
    /// `HOT_RESET_SUPPORT`.
    pub const HOT_RESET_SUPPORT: u32 = 0x10;
    /// `ERROR_RECOVERY_SUPPORT`.
    pub const ERROR_RECOVERY_SUPPORT: u32 = 0x20;
    /// `MASTER_SUPPORT`.
    pub const MASTER_SUPPORT: u32 = 0x40;
}

/// `FUNC_DRV_RGTR_REQ_ENABLES_*`.
pub mod rgtr_enables {
    /// `OS_TYPE`.
    pub const OS_TYPE: u32 = 0x1;
    /// `VER`.
    pub const VER: u32 = 0x2;
    /// `ASYNC_EVENT_FWD`.
    pub const ASYNC_EVENT_FWD: u32 = 0x10;
}

/// `FUNC_DRV_RGTR_REQ_OS_TYPE_LINUX`.
pub const OS_TYPE_LINUX: u16 = 0x24;

/// HWRM_FUNC_DRV_RGTR (`bnxt_hwrm_func_drv_rgtr()`): register the driver
/// and the async events it wants forwarded. No VF request forwarding
/// (this driver does not run SR-IOV).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncDrvRgtr {
    /// `flags`.
    pub flags: u32,
    /// `os_type`.
    pub os_type: u16,
    /// Driver version (major, minor, update).
    pub version: (u16, u16, u16),
    /// `async_event_fwd`: bit `n` asks for event id `n`.
    pub async_events: [u32; 8],
}

impl FuncDrvRgtr {
    /// The async event bitmap of `ids`.
    #[must_use]
    pub const fn event_bitmap(ids: &[u16]) -> [u32; 8] {
        let mut m = [0u32; 8];
        let mut i = 0;
        while i < ids.len() {
            let id = ids[i] as usize;
            if id < 256 {
                m[id / 32] |= 1 << (id % 32);
            }
            i += 1;
        }
        m
    }
}

impl Command for FuncDrvRgtr {
    const REQ_TYPE: u16 = req_type::FUNC_DRV_RGTR;
    const LEN: usize = 0x70;
    type Output = u32;
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, self.flags);
        r.u32(
            0x14,
            rgtr_enables::OS_TYPE | rgtr_enables::VER | rgtr_enables::ASYNC_EVENT_FWD,
        );
        r.u16(0x18, self.os_type);
        let (maj, min, upd) = self.version;
        r.u8(0x1a, maj as u8);
        r.u8(0x1b, min as u8);
        r.u8(0x1c, upd as u8);
        for (i, w) in self.async_events.iter().enumerate() {
            r.u32(0x48 + 4 * i, *w);
        }
        r.u16(0x68, maj);
        r.u16(0x6a, min);
        r.u16(0x6c, upd);
    }
    fn decode(s: &impl ByteSource) -> u32 {
        s.u32_at(0x08)
    }
}

/// HWRM_FUNC_DRV_UNRGTR (`bnxt_hwrm_func_drv_unrgtr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncDrvUnrgtr;

impl Command for FuncDrvUnrgtr {
    const REQ_TYPE: u16 = req_type::FUNC_DRV_UNRGTR;
    const LEN: usize = 0x18;
    type Output = ();
    fn encode(&self, _: &mut Req<'_>) {}
    fn decode(_: &impl ByteSource) {}
}

/// `FUNC_CFG_REQ_ENABLES_*` this driver sets.
pub mod cfg_enables {
    /// `NUM_RSSCOS_CTXS`.
    pub const NUM_RSSCOS_CTXS: u32 = 0x4;
    /// `NUM_CMPL_RINGS`.
    pub const NUM_CMPL_RINGS: u32 = 0x8;
    /// `NUM_TX_RINGS`.
    pub const NUM_TX_RINGS: u32 = 0x10;
    /// `NUM_RX_RINGS`.
    pub const NUM_RX_RINGS: u32 = 0x20;
    /// `NUM_VNICS`.
    pub const NUM_VNICS: u32 = 0x80;
    /// `NUM_STAT_CTXS`.
    pub const NUM_STAT_CTXS: u32 = 0x100;
    /// `ASYNC_EVENT_CR`.
    pub const ASYNC_EVENT_CR: u32 = 0x4000;
    /// `NUM_HW_RING_GRPS`.
    pub const NUM_HW_RING_GRPS: u32 = 0x8_0000;
    /// `NUM_MSIX`.
    pub const NUM_MSIX: u32 = 0x20_0000;
}

/// HWRM_FUNC_CFG for this function, the 128-byte prefix Linux sends to
/// older firmware (`bnxt_hwrm_func_cfg_short_req_init()`): ring
/// reservations (`__bnxt_hwrm_reserve_pf_rings()`) and the async event
/// ring (`bnxt_hwrm_set_async_event_cr()`). A field is sent only when
/// its enable bit is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncCfgReq {
    /// `enables`.
    pub enables: u32,
    /// `num_msix`.
    pub num_msix: u16,
    /// `num_rsscos_ctxs`.
    pub num_rsscos_ctxs: u16,
    /// `num_cmpl_rings`.
    pub num_cmpl_rings: u16,
    /// `num_tx_rings`.
    pub num_tx_rings: u16,
    /// `num_rx_rings`.
    pub num_rx_rings: u16,
    /// `num_vnics`.
    pub num_vnics: u16,
    /// `num_stat_ctxs`.
    pub num_stat_ctxs: u16,
    /// `num_hw_ring_grps`.
    pub num_hw_ring_grps: u16,
    /// `async_event_cr`.
    pub async_event_cr: u16,
}

impl Command for FuncCfgReq {
    const REQ_TYPE: u16 = req_type::FUNC_CFG;
    const LEN: usize = 0x80;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, FID_SELF);
        r.u16(0x12, self.num_msix);
        r.u32(0x18, self.enables);
        r.u16(0x20, self.num_rsscos_ctxs);
        r.u16(0x22, self.num_cmpl_rings);
        r.u16(0x24, self.num_tx_rings);
        r.u16(0x26, self.num_rx_rings);
        r.u16(0x2a, self.num_vnics);
        r.u16(0x2c, self.num_stat_ctxs);
        r.u16(0x2e, self.num_hw_ring_grps);
        r.u16(0x50, self.async_event_cr);
    }
    fn decode(_: &impl ByteSource) {}
}

// ---------------------------------------------------------------------
// ERROR_RECOVERY_QCFG
// ---------------------------------------------------------------------

/// `ERROR_RECOVERY_QCFG_RESP_FLAGS_*`.
pub mod recovery_flags {
    /// `HOST`: the host performs the reset with the register sequence.
    pub const HOST: u32 = 0x1;
    /// `CO_CPU`: a co-processor does, asked through the KONG channel.
    pub const CO_CPU: u32 = 0x2;
}

/// HWRM_ERROR_RECOVERY_QCFG (`bnxt_hwrm_error_recovery_qcfg()`): where
/// the firmware's health, heartbeat and reset counter live, how often to
/// poll them and how to reset the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ErrorRecoveryQcfg;

/// One write of the host reset sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ResetStep {
    /// Where (a [`RegLoc`](crate::regs::RegLoc) word).
    pub reg: u32,
    /// What.
    pub val: u32,
    /// Milliseconds to wait after.
    pub delay_ms: u8,
}

/// Most reset steps the response carries (`reset_reg[16]`; Linux refuses
/// a count of 16 or more).
pub const MAX_RESET_STEPS: usize = 16;

/// What ERROR_RECOVERY_QCFG reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RecoveryCfg {
    /// `flags` ([`recovery_flags`]).
    pub flags: u32,
    /// `driver_polling_freq`, in deciseconds.
    pub polling_dsecs: u32,
    /// `master_func_wait_period`, deciseconds.
    pub master_func_wait_dsecs: u32,
    /// `normal_func_wait_period`, deciseconds.
    pub normal_func_wait_dsecs: u32,
    /// `master_func_wait_period_after_reset`, deciseconds.
    pub post_reset_wait_dsecs: u32,
    /// `max_bailout_time_after_reset`, deciseconds.
    pub post_reset_max_wait_dsecs: u32,
    /// `fw_health_status_reg`.
    pub health_reg: u32,
    /// `fw_heartbeat_reg`.
    pub heartbeat_reg: u32,
    /// `fw_reset_cnt_reg`.
    pub reset_cnt_reg: u32,
    /// `reset_inprogress_reg`.
    pub reset_inprog_reg: u32,
    /// `reset_inprogress_reg_mask`.
    pub reset_inprog_mask: u32,
    /// `reg_array_cnt`.
    pub steps: u8,
    /// `reset_reg[]`, `reset_reg_val[]`, `delay_after_reset[]`.
    pub reset: [ResetStep; MAX_RESET_STEPS],
}

impl Command for ErrorRecoveryQcfg {
    const REQ_TYPE: u16 = req_type::ERROR_RECOVERY_QCFG;
    const LEN: usize = 0x18;
    type Output = RecoveryCfg;
    fn encode(&self, _: &mut Req<'_>) {}
    fn decode(s: &impl ByteSource) -> RecoveryCfg {
        let mut reset = [ResetStep::default(); MAX_RESET_STEPS];
        for (i, st) in reset.iter_mut().enumerate() {
            *st = ResetStep {
                reg: s.u32_at(0x38 + 4 * i),
                val: s.u32_at(0x78 + 4 * i),
                delay_ms: s.u8_at(0xb8 + i),
            };
        }
        RecoveryCfg {
            flags: s.u32_at(0x08),
            polling_dsecs: s.u32_at(0x0c),
            master_func_wait_dsecs: s.u32_at(0x10),
            normal_func_wait_dsecs: s.u32_at(0x14),
            post_reset_wait_dsecs: s.u32_at(0x18),
            post_reset_max_wait_dsecs: s.u32_at(0x1c),
            health_reg: s.u32_at(0x20),
            heartbeat_reg: s.u32_at(0x24),
            reset_cnt_reg: s.u32_at(0x28),
            reset_inprog_reg: s.u32_at(0x2c),
            reset_inprog_mask: s.u32_at(0x30),
            steps: s.u8_at(0x37),
            reset,
        }
    }
}

// ---------------------------------------------------------------------
// PORT_PHY_QCFG, QUEUE_QPORTCFG
// ---------------------------------------------------------------------

/// HWRM_PORT_PHY_QCFG (`bnxt_update_link()`): the link as the firmware
/// sees it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortPhyQcfg;

/// `PORT_PHY_QCFG_RESP_LINK_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LinkState {
    /// `NO_LINK`.
    #[default]
    NoLink,
    /// `SIGNAL`: signal but no link.
    Signal,
    /// `LINK`.
    Up,
}

/// What PORT_PHY_QCFG reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Link {
    /// `link`.
    pub state: LinkState,
    /// `link_speed`, in Mb/s (the field counts 100 Mb/s units).
    pub speed_mbps: u32,
    /// `duplex_state` is FULL.
    pub full_duplex: bool,
    /// `pause` TX.
    pub pause_tx: bool,
    /// `pause` RX.
    pub pause_rx: bool,
    /// `phy_type`.
    pub phy_type: u8,
    /// `media_type`.
    pub media_type: u8,
}

impl Link {
    /// Is the link up?
    #[must_use]
    pub const fn is_up(&self) -> bool {
        matches!(self.state, LinkState::Up)
    }
}

impl Command for PortPhyQcfg {
    const REQ_TYPE: u16 = req_type::PORT_PHY_QCFG;
    const LEN: usize = 0x18;
    type Output = Link;
    fn encode(&self, _: &mut Req<'_>) {}
    fn decode(s: &impl ByteSource) -> Link {
        let pause = s.u8_at(0x0d);
        Link {
            state: match s.u8_at(0x08) {
                0x2 => LinkState::Up,
                0x1 => LinkState::Signal,
                _ => LinkState::NoLink,
            },
            speed_mbps: u32::from(s.u16_at(0x0a)) * 100,
            full_duplex: s.u8_at(0x36) == 1,
            pause_tx: pause & 0x1 != 0,
            pause_rx: pause & 0x2 != 0,
            phy_type: s.u8_at(0x23),
            media_type: s.u8_at(0x24),
        }
    }
}

/// HWRM_QUEUE_QPORTCFG (`bnxt_hwrm_queue_qportcfg()`): the CoS queues of
/// the port; a TX ring names one of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueueQportcfg;

/// What QUEUE_QPORTCFG reported (the first queue is the one Linux puts
/// traffic class 0 on).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Queues {
    /// `max_configurable_queues`.
    pub max_queues: u8,
    /// `queue_id0`.
    pub queue_id0: u8,
    /// `queue_id0_service_profile`.
    pub profile0: u8,
}

impl Command for QueueQportcfg {
    const REQ_TYPE: u16 = req_type::QUEUE_QPORTCFG;
    const LEN: usize = 0x18;
    type Output = Queues;
    fn encode(&self, _: &mut Req<'_>) {}
    fn decode(s: &impl ByteSource) -> Queues {
        Queues {
            max_queues: s.u8_at(0x08),
            queue_id0: s.u8_at(0x0f),
            profile0: s.u8_at(0x10),
        }
    }
}

// ---------------------------------------------------------------------
// Rings, ring groups, statistics contexts
// ---------------------------------------------------------------------

/// `RING_ALLOC_REQ_RING_TYPE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum RingType {
    /// `L2_CMPL`: a completion ring.
    L2Cmpl = 0x0,
    /// `TX`.
    Tx = 0x1,
    /// `RX`.
    Rx = 0x2,
    /// `RX_AGG`.
    RxAgg = 0x4,
    /// `NQ`: a notification queue (P5 and later).
    Nq = 0x5,
}

/// `RING_ALLOC_REQ_ENABLES_*`.
pub mod ring_enables {
    /// `RX_RING_ID_VALID`.
    pub const RX_RING_ID_VALID: u32 = 0x40;
    /// `NQ_RING_ID_VALID`.
    pub const NQ_RING_ID_VALID: u32 = 0x80;
    /// `RX_BUF_SIZE_VALID`.
    pub const RX_BUF_SIZE_VALID: u32 = 0x100;
}

/// `RING_ALLOC_REQ_INT_MODE_MSIX`.
pub const INT_MODE_MSIX: u8 = 0x2;

/// HWRM_RING_ALLOC (`hwrm_ring_alloc_send_msg()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingAlloc {
    /// `ring_type`.
    pub ring_type: RingType,
    /// `enables`.
    pub enables: u32,
    /// `page_tbl_addr`: the ring itself, or its page table when
    /// `page_tbl_depth` is 1.
    pub page_tbl_addr: u64,
    /// `page_size` (log2), sent with a page table.
    pub page_size: u8,
    /// `page_tbl_depth`.
    pub page_tbl_depth: u8,
    /// `length`: entries.
    pub length: u32,
    /// `logical_id`: the doorbell / MSI-X index.
    pub logical_id: u16,
    /// `cmpl_ring_id` (TX).
    pub cmpl_ring_id: u16,
    /// `queue_id` (TX).
    pub queue_id: u16,
    /// `rx_buf_size` (P5 RX and AGG).
    pub rx_buf_size: u16,
    /// `rx_ring_id` (P5 AGG).
    pub rx_ring_id: u16,
    /// `nq_ring_id` (P5 CMPL, RX, AGG).
    pub nq_ring_id: u16,
    /// `stat_ctx_id`.
    pub stat_ctx_id: u32,
    /// `int_mode`.
    pub int_mode: u8,
    /// `cq_handle` (P5 CMPL): what this CQ's notifications carry.
    pub cq_handle: u64,
}

impl RingAlloc {
    /// A request of `ring_type` with every optional field unset.
    #[must_use]
    pub const fn new(
        ring_type: RingType,
        page_tbl_addr: u64,
        length: u32,
        logical_id: u16,
    ) -> Self {
        Self {
            ring_type,
            enables: 0,
            page_tbl_addr,
            page_size: 0,
            page_tbl_depth: 0,
            length,
            logical_id,
            cmpl_ring_id: INVALID_RING,
            queue_id: 0,
            rx_buf_size: 0,
            rx_ring_id: 0,
            nq_ring_id: 0,
            stat_ctx_id: INVALID_STAT_CTX,
            int_mode: 0,
            cq_handle: 0,
        }
    }
}

impl Command for RingAlloc {
    const REQ_TYPE: u16 = req_type::RING_ALLOC;
    const LEN: usize = 0x60;
    type Output = u16;
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, self.enables);
        r.u8(0x14, self.ring_type as u8);
        r.u64(0x18, self.page_tbl_addr);
        r.u8(0x24, self.page_size);
        r.u8(0x25, self.page_tbl_depth);
        r.u32(0x28, self.length);
        r.u16(0x2c, self.logical_id);
        r.u16(0x2e, self.cmpl_ring_id);
        r.u16(0x30, self.queue_id);
        r.u16(0x32, self.rx_buf_size);
        r.u16(0x34, self.rx_ring_id);
        r.u16(0x36, self.nq_ring_id);
        r.u32(0x40, self.stat_ctx_id);
        r.u8(0x4c, self.int_mode);
        r.u64(0x50, self.cq_handle);
    }
    fn decode(s: &impl ByteSource) -> u16 {
        s.u16_at(0x08)
    }
}

/// HWRM_RING_FREE (`hwrm_ring_free_send_msg()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingFree {
    /// `ring_type`.
    pub ring_type: RingType,
    /// `ring_id`.
    pub ring_id: u16,
}

impl Command for RingFree {
    const REQ_TYPE: u16 = req_type::RING_FREE;
    const LEN: usize = 0x20;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u8(0x10, self.ring_type as u8);
        r.u16(0x12, self.ring_id);
    }
    fn decode(_: &impl ByteSource) {}
}

/// HWRM_RING_GRP_ALLOC (`bnxt_hwrm_ring_grp_alloc()`, chips before P5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingGrpAlloc {
    /// `cr`: the completion ring.
    pub cr: u16,
    /// `rr`: the RX ring.
    pub rr: u16,
    /// `ar`: the aggregation ring, or [`INVALID_RING`].
    pub ar: u16,
    /// `sc`: the statistics context.
    pub sc: u16,
}

impl Command for RingGrpAlloc {
    const REQ_TYPE: u16 = req_type::RING_GRP_ALLOC;
    const LEN: usize = 0x18;
    type Output = u32;
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, self.cr);
        r.u16(0x12, self.rr);
        r.u16(0x14, self.ar);
        r.u16(0x16, self.sc);
    }
    fn decode(s: &impl ByteSource) -> u32 {
        s.u32_at(0x08)
    }
}

/// HWRM_RING_GRP_FREE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingGrpFree(pub u32);

impl Command for RingGrpFree {
    const REQ_TYPE: u16 = req_type::RING_GRP_FREE;
    const LEN: usize = 0x18;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, self.0);
    }
    fn decode(_: &impl ByteSource) {}
}

/// HWRM_STAT_CTX_ALLOC (`bnxt_hwrm_stat_ctx_alloc()`): counters DMA'd to
/// `stats_dma_addr` every `update_period_ms`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatCtxAlloc {
    /// `stats_dma_addr`.
    pub stats_dma_addr: u64,
    /// `update_period_ms`.
    pub update_period_ms: u32,
    /// `stats_dma_length`.
    pub stats_dma_length: u16,
}

impl Command for StatCtxAlloc {
    const REQ_TYPE: u16 = req_type::STAT_CTX_ALLOC;
    const LEN: usize = 0x30;
    type Output = u32;
    fn encode(&self, r: &mut Req<'_>) {
        r.u64(0x10, self.stats_dma_addr);
        r.u32(0x18, self.update_period_ms);
        r.u16(0x1e, self.stats_dma_length);
    }
    fn decode(s: &impl ByteSource) -> u32 {
        s.u32_at(0x08)
    }
}

/// HWRM_STAT_CTX_FREE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatCtxFree(pub u32);

impl Command for StatCtxFree {
    const REQ_TYPE: u16 = req_type::STAT_CTX_FREE;
    const LEN: usize = 0x18;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, self.0);
    }
    fn decode(_: &impl ByteSource) {}
}

// ---------------------------------------------------------------------
// VNICs and L2 filters
// ---------------------------------------------------------------------

/// HWRM_VNIC_ALLOC (`bnxt_hwrm_vnic_alloc()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VnicAlloc {
    /// `VNIC_ALLOC_REQ_FLAGS_DEFAULT`: the function's default VNIC.
    pub default: bool,
}

impl Command for VnicAlloc {
    const REQ_TYPE: u16 = req_type::VNIC_ALLOC;
    const LEN: usize = 0x18;
    type Output = u32;
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, u32::from(self.default));
    }
    fn decode(s: &impl ByteSource) -> u32 {
        s.u32_at(0x08)
    }
}

/// HWRM_VNIC_FREE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VnicFree(pub u32);

impl Command for VnicFree {
    const REQ_TYPE: u16 = req_type::VNIC_FREE;
    const LEN: usize = 0x18;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, self.0);
    }
    fn decode(_: &impl ByteSource) {}
}

/// `VNIC_CFG_REQ_ENABLES_*`.
pub mod vnic_enables {
    /// `DFLT_RING_GRP`.
    pub const DFLT_RING_GRP: u32 = 0x1;
    /// `MRU`.
    pub const MRU: u32 = 0x10;
    /// `DEFAULT_RX_RING_ID`.
    pub const DEFAULT_RX_RING_ID: u32 = 0x20;
    /// `DEFAULT_CMPL_RING_ID`.
    pub const DEFAULT_CMPL_RING_ID: u32 = 0x40;
}

/// Where a VNIC delivers: a ring group (before P5) or an RX ring and its
/// completion ring (P5 and later).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VnicTarget {
    /// `dflt_ring_grp`.
    Group(u16),
    /// `default_rx_ring_id`, `default_cmpl_ring_id`.
    Rings {
        /// RX ring.
        rx: u16,
        /// Its completion ring.
        cmpl: u16,
    },
}

/// HWRM_VNIC_CFG (`bnxt_hwrm_vnic_cfg()`), without RSS, COS or LB rules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VnicCfg {
    /// `vnic_id`.
    pub vnic_id: u16,
    /// Where it delivers.
    pub target: VnicTarget,
    /// `mru` (MTU plus `VLAN_ETH_HLEN`).
    pub mru: u16,
}

impl Command for VnicCfg {
    const REQ_TYPE: u16 = req_type::VNIC_CFG;
    const LEN: usize = 0x30;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        // Linux sends MRU unconditionally ("vnic_mru:"); the enable bit
        // is set only with an RSS rule, and firmware takes the field.
        let mut enables = 0;
        match self.target {
            VnicTarget::Group(g) => {
                enables |= vnic_enables::DFLT_RING_GRP;
                r.u16(0x1a, g);
                r.u16(0x1c, 0xffff); // rss_rule
                r.u16(0x1e, 0xffff); // cos_rule
                r.u16(0x20, 0xffff); // lb_rule
            }
            VnicTarget::Rings { rx, cmpl } => {
                enables |= vnic_enables::DEFAULT_RX_RING_ID | vnic_enables::DEFAULT_CMPL_RING_ID;
                r.u16(0x24, rx);
                r.u16(0x26, cmpl);
            }
        }
        r.u32(0x14, enables);
        r.u16(0x18, self.vnic_id);
        r.u16(0x22, self.mru);
    }
    fn decode(_: &impl ByteSource) {}
}

/// `CFA_L2_FILTER_ALLOC_REQ_*`.
pub mod l2_filter {
    /// `FLAGS_PATH_RX`.
    pub const FLAGS_PATH_RX: u32 = 0x1;
    /// `FLAGS_OUTERMOST`.
    pub const FLAGS_OUTERMOST: u32 = 0x8;
    /// `ENABLES_L2_ADDR`.
    pub const ENABLES_L2_ADDR: u32 = 0x1;
    /// `ENABLES_L2_ADDR_MASK`.
    pub const ENABLES_L2_ADDR_MASK: u32 = 0x2;
    /// `ENABLES_DST_ID`.
    pub const ENABLES_DST_ID: u32 = 0x8000;
}

/// HWRM_CFA_L2_FILTER_ALLOC (`bnxt_hwrm_l2_filter_alloc()`): steer frames
/// to `mac` into the VNIC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct L2FilterAlloc {
    /// `l2_addr`.
    pub mac: [u8; 6],
    /// `dst_id`: the VNIC.
    pub vnic_id: u16,
    /// `FLAGS_OUTERMOST` (every chip but Nitro A0).
    pub outermost: bool,
}

impl Command for L2FilterAlloc {
    const REQ_TYPE: u16 = req_type::CFA_L2_FILTER_ALLOC;
    const LEN: usize = 0x60;
    type Output = u64;
    fn encode(&self, r: &mut Req<'_>) {
        let mut flags = l2_filter::FLAGS_PATH_RX;
        if self.outermost {
            flags |= l2_filter::FLAGS_OUTERMOST;
        }
        r.u32(0x10, flags);
        r.u32(
            0x14,
            l2_filter::ENABLES_L2_ADDR
                | l2_filter::ENABLES_DST_ID
                | l2_filter::ENABLES_L2_ADDR_MASK,
        );
        r.bytes(0x18, &self.mac);
        r.bytes(0x20, &[0xff; 6]);
        r.u16(0x4e, self.vnic_id);
    }
    fn decode(s: &impl ByteSource) -> u64 {
        s.u64_at(0x08)
    }
}

/// HWRM_CFA_L2_FILTER_FREE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct L2FilterFree(pub u64);

impl Command for L2FilterFree {
    const REQ_TYPE: u16 = req_type::CFA_L2_FILTER_FREE;
    const LEN: usize = 0x18;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u64(0x10, self.0);
    }
    fn decode(_: &impl ByteSource) {}
}

/// `CFA_L2_SET_RX_MASK_REQ_MASK_*`.
pub mod rx_mask {
    /// `MCAST`: the multicast list.
    pub const MCAST: u32 = 0x2;
    /// `ALL_MCAST`.
    pub const ALL_MCAST: u32 = 0x4;
    /// `BCAST`.
    pub const BCAST: u32 = 0x8;
    /// `PROMISCUOUS`.
    pub const PROMISCUOUS: u32 = 0x10;
}

/// HWRM_CFA_L2_SET_RX_MASK (`bnxt_hwrm_cfa_l2_set_rx_mask()`), without a
/// multicast or VLAN table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetRxMask {
    /// `vnic_id`.
    pub vnic_id: u32,
    /// `mask` ([`rx_mask`]).
    pub mask: u32,
}

impl Command for SetRxMask {
    const REQ_TYPE: u16 = req_type::CFA_L2_SET_RX_MASK;
    const LEN: usize = 0x38;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u32(0x10, self.vnic_id);
        r.u32(0x14, self.mask & !rx_mask::MCAST);
    }
    fn decode(_: &impl ByteSource) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn enc<C: Command>(c: &C) -> [u8; 128] {
        let mut b = [0u8; 128];
        c.encode(&mut Req(&mut b[..C::LEN]));
        b
    }

    #[test]
    fn every_request_fits_the_default_window() {
        // Requests go through the 128-byte window unless the firmware
        // asks for short commands.
        const LENS: [usize; 22] = [
            VerGet::LEN,
            FuncReset::LEN,
            FuncQcaps::LEN,
            FuncQcfg::LEN,
            FuncResourceQcaps::LEN,
            FuncDrvRgtr::LEN,
            FuncDrvUnrgtr::LEN,
            FuncCfgReq::LEN,
            ErrorRecoveryQcfg::LEN,
            PortPhyQcfg::LEN,
            QueueQportcfg::LEN,
            RingAlloc::LEN,
            RingFree::LEN,
            RingGrpAlloc::LEN,
            RingGrpFree::LEN,
            StatCtxAlloc::LEN,
            StatCtxFree::LEN,
            VnicAlloc::LEN,
            VnicFree::LEN,
            VnicCfg::LEN,
            L2FilterAlloc::LEN,
            SetRxMask::LEN,
        ];
        for l in LENS {
            assert!(l <= super::super::hwrm::MAX_REQ_LEN && l % 4 == 0 && l >= 16);
        }
    }

    #[test]
    fn ring_alloc_lands_at_hsi_offsets() {
        let mut c = RingAlloc::new(RingType::L2Cmpl, 0x1234_5000, 256, 3);
        c.enables = ring_enables::NQ_RING_ID_VALID;
        c.nq_ring_id = 9;
        c.cq_handle = 0x0100_0002;
        let b = enc(&c);
        assert_eq!(u32::from_le_bytes(b[0x10..0x14].try_into().unwrap()), 0x80);
        assert_eq!(b[0x14], 0);
        assert_eq!(
            u64::from_le_bytes(b[0x18..0x20].try_into().unwrap()),
            0x1234_5000
        );
        assert_eq!(u32::from_le_bytes(b[0x28..0x2c].try_into().unwrap()), 256);
        assert_eq!(u16::from_le_bytes([b[0x2c], b[0x2d]]), 3);
        assert_eq!(u16::from_le_bytes([b[0x36], b[0x37]]), 9);
        assert_eq!(
            u32::from_le_bytes(b[0x40..0x44].try_into().unwrap()),
            INVALID_STAT_CTX
        );
        assert_eq!(
            u64::from_le_bytes(b[0x50..0x58].try_into().unwrap()),
            0x0100_0002
        );
    }

    #[test]
    fn async_event_bitmap() {
        let m = FuncDrvRgtr::event_bitmap(&[0, 2, 9, 0x20, 0x33]);
        assert_eq!(m[0], 1 | 4 | (1 << 9));
        assert_eq!(m[1], 1 | (1 << 0x13));
    }

    #[test]
    fn ver_get_decodes_the_16_bit_version_when_newer_than_1_8_3() {
        let mut r = [0u8; 0xb0];
        r[8..11].copy_from_slice(&[1, 10, 2]);
        r[0x0c..0x10].copy_from_slice(&[20, 1, 2, 3]);
        r[0x88..0x8a].copy_from_slice(&218u16.to_le_bytes());
        r[0x18] = 0xc;
        r[0x70..0x72].copy_from_slice(&0x1750u16.to_le_bytes());
        let v = VerGet::decode(&&r[..]);
        assert_eq!(v.fw.0, 218);
        assert!(v.short_cmd());
        assert_eq!(v.chip_num, 0x1750);
        assert_eq!(v.spec_code(), 0x10a02);
        r[0x88] = 0;
        r[0x89] = 0;
        assert_eq!(VerGet::decode(&&r[..]).fw, (20, 1, 2, 3));
    }
}
