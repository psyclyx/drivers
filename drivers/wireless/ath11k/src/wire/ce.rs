//! Copy Engine ring descriptors (`hal_desc.h`: `struct
//! hal_ce_srng_src_desc`, `hal_ce_srng_dest_desc`,
//! `hal_ce_srng_dst_status_desc`; the same layout in ath12k), and the CE
//! configuration records the host sends the firmware over QMI (`ce.h`:
//! `struct ce_pipe_config`, `struct service_to_pipe`).
//!
//! Every field is little-endian; addresses are 40 bits (low 32 plus an
//! 8-bit high part).

/// `HAL_CE_SRC_DESC_ADDR_INFO_ADDR_HI` / `HAL_CE_DEST_DESC_ADDR_INFO_ADDR_HI`.
const ADDR_HI_MASK: u32 = 0xff;
/// `HAL_CE_SRC_DESC_ADDR_INFO_BYTE_SWAP`.
const BYTE_SWAP: u32 = 1 << 9;
/// `HAL_CE_SRC_DESC_ADDR_INFO_GATHER`.
const GATHER: u32 = 1 << 11;
/// `HAL_CE_SRC_DESC_ADDR_INFO_LEN` / `HAL_CE_DST_STATUS_DESC_FLAGS_LEN` shift.
const LEN_SHIFT: u32 = 16;
/// `HAL_CE_SRC_DESC_META_INFO_DATA`.
const META_MASK: u32 = 0xffff;
/// `*_RING_ID` (27..20).
const RING_ID_SHIFT: u32 = 20;
/// `HAL_SRNG_DESC_LOOP_CNT` (31..28).
const LOOP_CNT_SHIFT: u32 = 28;

/// The largest address a CE descriptor holds (40 bits).
pub const MAX_ADDR: u64 = (1 << 40) - 1;

/// `struct hal_ce_srng_src_desc` (16 bytes, 4 dwords).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SrcDesc {
    /// Buffer bus address (40 bits).
    pub addr: u64,
    /// Bytes to send (`LEN`, 16 bits).
    pub len: u16,
    /// `META_INFO_DATA`: the transfer id (Linux passes the HTC endpoint).
    pub meta: u16,
    /// `BYTE_SWAP`: the CE swaps the data (big-endian hosts).
    pub byte_swap: bool,
    /// `GATHER`: more descriptors follow for this transfer.
    pub gather: bool,
}

impl SrcDesc {
    /// Size in bytes.
    pub const SIZE: usize = 16;
    /// Size in dwords (the SRNG `entry_size`).
    pub const DWORDS: u32 = 4;

    /// `ath11k_hal_ce_src_set_desc()`.
    #[must_use]
    pub const fn encode(&self) -> [u8; 16] {
        let info = ((self.addr >> 32) as u32 & ADDR_HI_MASK)
            | if self.byte_swap { BYTE_SWAP } else { 0 }
            | if self.gather { GATHER } else { 0 }
            | ((self.len as u32) << LEN_SHIFT);
        dwords([self.addr as u32, info, self.meta as u32 & META_MASK, 0])
    }

    /// Decode (a model reading what the host wrote). The device-owned
    /// `flags` dword is ignored.
    #[must_use]
    pub const fn decode(b: &[u8; 16]) -> Self {
        let d = read_dwords(b);
        Self {
            addr: ((d[1] & ADDR_HI_MASK) as u64) << 32 | d[0] as u64,
            len: (d[1] >> LEN_SHIFT) as u16,
            meta: (d[2] & META_MASK) as u16,
            byte_swap: d[1] & BYTE_SWAP != 0,
            gather: d[1] & GATHER != 0,
        }
    }
}

/// `struct hal_ce_srng_dest_desc` (8 bytes, 2 dwords): a receive buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DstDesc {
    /// Buffer bus address (40 bits).
    pub addr: u64,
}

impl DstDesc {
    /// Size in bytes.
    pub const SIZE: usize = 8;
    /// Size in dwords.
    pub const DWORDS: u32 = 2;

    /// `ath11k_hal_ce_dst_set_desc()`.
    #[must_use]
    pub const fn encode(&self) -> [u8; 8] {
        let lo = (self.addr as u32).to_le_bytes();
        let hi = ((self.addr >> 32) as u32 & ADDR_HI_MASK).to_le_bytes();
        [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1], hi[2], hi[3]]
    }

    /// Decode.
    #[must_use]
    pub const fn decode(b: &[u8; 8]) -> Self {
        let lo = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let hi = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        Self {
            addr: ((hi & ADDR_HI_MASK) as u64) << 32 | lo as u64,
        }
    }
}

/// `struct hal_ce_srng_dst_status_desc` (16 bytes, 4 dwords): what the
/// device reports for one received buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StatusDesc {
    /// Bytes received (`FLAGS_LEN`).
    pub len: u16,
    /// `META_INFO_DATA`.
    pub meta: u16,
    /// `META_INFO_RING_ID`.
    pub ring_id: u8,
    /// `META_INFO_LOOP_CNT`.
    pub loop_cnt: u8,
    /// `FLAGS_BYTE_SWAP`.
    pub byte_swap: bool,
}

impl StatusDesc {
    /// Size in bytes.
    pub const SIZE: usize = 16;
    /// Size in dwords.
    pub const DWORDS: u32 = 4;
    /// Byte offset of the `flags` dword.
    pub const FLAGS: usize = 0;

    /// Decode (`ath11k_hal_ce_dst_status_get_length()` reads `FLAGS_LEN`).
    #[must_use]
    pub const fn decode(b: &[u8; 16]) -> Self {
        let d = read_dwords(b);
        Self {
            len: (d[0] >> LEN_SHIFT) as u16,
            meta: (d[3] & META_MASK) as u16,
            ring_id: ((d[3] >> RING_ID_SHIFT) & 0xff) as u8,
            loop_cnt: (d[3] >> LOOP_CNT_SHIFT) as u8,
            byte_swap: d[0] & BYTE_SWAP != 0,
        }
    }

    /// Encode (the device side, for models).
    #[must_use]
    pub const fn encode(&self) -> [u8; 16] {
        let flags = ((self.len as u32) << LEN_SHIFT) | if self.byte_swap { BYTE_SWAP } else { 0 };
        let meta = self.meta as u32
            | (self.ring_id as u32) << RING_ID_SHIFT
            | ((self.loop_cnt as u32 & 0xf) << LOOP_CNT_SHIFT);
        dwords([flags, 0, 0, meta])
    }

    /// The `flags` dword with `LEN` cleared: Linux clears it after reading
    /// so a stale length is never taken for a new one.
    #[must_use]
    pub const fn cleared_flags(flags: u32) -> u32 {
        flags & !(0xffff << LEN_SHIFT)
    }
}

/// `PIPEDIR_*` (`ce.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum PipeDir {
    /// `PIPEDIR_NONE`.
    None = 0,
    /// `PIPEDIR_IN`: target → host.
    In = 1,
    /// `PIPEDIR_OUT`: host → target.
    Out = 2,
    /// `PIPEDIR_INOUT`.
    InOut = 3,
    /// `PIPEDIR_INOUT_H2H`: host to host.
    InOutH2h = 4,
}

/// `CE_ATTR_BYTE_SWAP_DATA`.
pub const CE_ATTR_BYTE_SWAP_DATA: u32 = 2;
/// `CE_ATTR_DIS_INTR`: the pipe raises no interrupt; completions are polled.
pub const CE_ATTR_DIS_INTR: u32 = 8;

/// `struct ce_pipe_config`: one pipe as the target configures it (sent in
/// `QMI_WLANFW_WLAN_CFG_REQ` as `qmi_wlanfw_ce_tgt_pipe_cfg_s_v01`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CePipeConfig {
    /// `pipenum`.
    pub pipe: u32,
    /// `pipedir`.
    pub dir: PipeDir,
    /// `nentries`.
    pub nentries: u32,
    /// `nbytes_max`.
    pub nbytes_max: u32,
    /// `flags` (`CE_ATTR_*`).
    pub flags: u32,
}

impl CePipeConfig {
    /// Encoded size in the QMI message (five `u32`s; the `reserved` word
    /// of `struct ce_pipe_config` is not sent).
    pub const QMI_SIZE: usize = 20;
    /// The QMI encoding.
    #[must_use]
    pub const fn encode_qmi(&self) -> [u8; 20] {
        let w = [
            self.pipe,
            self.dir as u32,
            self.nentries,
            self.nbytes_max,
            self.flags,
        ];
        let mut b = [0; 20];
        let mut i = 0;
        while i < 5 {
            let x = w[i].to_le_bytes();
            b[4 * i] = x[0];
            b[4 * i + 1] = x[1];
            b[4 * i + 2] = x[2];
            b[4 * i + 3] = x[3];
            i += 1;
        }
        b
    }
}

/// `struct service_to_pipe`: which pipe carries an HTC service in one
/// direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ServiceToPipe {
    /// `service_id` (`ATH11K_HTC_SVC_ID_*`).
    pub service: u16,
    /// `pipedir`.
    pub dir: PipeDir,
    /// `pipenum`.
    pub pipe: u8,
}

impl ServiceToPipe {
    /// Encoded size in the QMI message (`qmi_wlanfw_ce_svc_pipe_cfg_s_v01`).
    pub const QMI_SIZE: usize = 12;
    /// The QMI encoding.
    #[must_use]
    pub const fn encode_qmi(&self) -> [u8; 12] {
        let a = (self.service as u32).to_le_bytes();
        let b = (self.dir as u32).to_le_bytes();
        let c = (self.pipe as u32).to_le_bytes();
        [
            a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], c[0], c[1], c[2], c[3],
        ]
    }
}

const fn dwords(d: [u32; 4]) -> [u8; 16] {
    let mut b = [0; 16];
    let mut i = 0;
    while i < 4 {
        let x = d[i].to_le_bytes();
        b[4 * i] = x[0];
        b[4 * i + 1] = x[1];
        b[4 * i + 2] = x[2];
        b[4 * i + 3] = x[3];
        i += 1;
    }
    b
}

const fn read_dwords(b: &[u8; 16]) -> [u32; 4] {
    let mut d = [0; 4];
    let mut i = 0;
    while i < 4 {
        d[i] = u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]);
        i += 1;
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    #[test]
    fn src_desc_layout() {
        let d = SrcDesc {
            addr: 0x12_3456_7890,
            len: 0x40,
            meta: 2,
            byte_swap: false,
            gather: false,
        };
        let b = d.encode();
        assert_eq!(&b[0..4], &0x3456_7890u32.to_le_bytes());
        assert_eq!(&b[4..8], &(0x12u32 | 0x40 << 16).to_le_bytes());
        assert_eq!(&b[8..12], &2u32.to_le_bytes());
    }

    proptest! {
        #[test]
        fn src_round_trip(addr in 0u64..=MAX_ADDR, len: u16, meta: u16, s: bool, g: bool) {
            let d = SrcDesc { addr, len, meta, byte_swap: s, gather: g };
            prop_assert_eq!(SrcDesc::decode(&d.encode()), d);
        }
        #[test]
        fn dst_round_trip(addr in 0u64..=MAX_ADDR) {
            let d = DstDesc { addr };
            prop_assert_eq!(DstDesc::decode(&d.encode()), d);
        }
        #[test]
        fn status_round_trip(len: u16, meta: u16, ring_id: u8, loop_cnt in 0u8..16, s: bool) {
            let d = StatusDesc { len, meta, ring_id, loop_cnt, byte_swap: s };
            prop_assert_eq!(StatusDesc::decode(&d.encode()), d);
            let flags = u32::from_le_bytes(d.encode()[0..4].try_into().unwrap());
            prop_assert_eq!(StatusDesc::cleared_flags(flags) >> 16, 0);
        }
    }
}
