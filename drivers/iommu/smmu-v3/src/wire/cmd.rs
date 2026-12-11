//! Command queue entries (IHI 0070 §4 "Commands"; Linux
//! `enum arm_smmu_cmdq_opcode`, `arm_smmu_make_cmd_*()` in
//! `arm-smmu-v3.h`).
//!
//! A command is two little-endian qwords. The constructors below are
//! Linux's `arm_smmu_make_cmd_*` one for one; the accessors decode what a
//! trace reader or a device model needs.

use hw::bits::Field;

use super::{get, prep};

/// Bytes per command (`1 << CMDQ_ENT_SZ_SHIFT`).
pub const CMDQ_ENT_SZ_SHIFT: u8 = 4;
/// Qwords per command (`CMDQ_ENT_DWORDS`).
pub const CMDQ_ENT_DWORDS: usize = 2;

/// `CMDQ_OP_PREFETCH_CFG`.
pub const CMDQ_OP_PREFETCH_CFG: u8 = 0x1;
/// `CMDQ_OP_CFGI_STE`.
pub const CMDQ_OP_CFGI_STE: u8 = 0x3;
/// `CMDQ_OP_CFGI_ALL`.
pub const CMDQ_OP_CFGI_ALL: u8 = 0x4;
/// `CMDQ_OP_CFGI_CD`.
pub const CMDQ_OP_CFGI_CD: u8 = 0x5;
/// `CMDQ_OP_CFGI_CD_ALL`.
pub const CMDQ_OP_CFGI_CD_ALL: u8 = 0x6;
/// `CMDQ_OP_TLBI_NH_ALL`.
pub const CMDQ_OP_TLBI_NH_ALL: u8 = 0x10;
/// `CMDQ_OP_TLBI_NH_ASID`.
pub const CMDQ_OP_TLBI_NH_ASID: u8 = 0x11;
/// `CMDQ_OP_TLBI_NH_VA`.
pub const CMDQ_OP_TLBI_NH_VA: u8 = 0x12;
/// `CMDQ_OP_TLBI_NH_VAA`.
pub const CMDQ_OP_TLBI_NH_VAA: u8 = 0x13;
/// `CMDQ_OP_TLBI_EL2_ALL`.
pub const CMDQ_OP_TLBI_EL2_ALL: u8 = 0x20;
/// `CMDQ_OP_TLBI_EL2_ASID`.
pub const CMDQ_OP_TLBI_EL2_ASID: u8 = 0x21;
/// `CMDQ_OP_TLBI_EL2_VA`.
pub const CMDQ_OP_TLBI_EL2_VA: u8 = 0x22;
/// `CMDQ_OP_TLBI_S12_VMALL`.
pub const CMDQ_OP_TLBI_S12_VMALL: u8 = 0x28;
/// `CMDQ_OP_TLBI_S2_IPA`.
pub const CMDQ_OP_TLBI_S2_IPA: u8 = 0x2a;
/// `CMDQ_OP_TLBI_NSNH_ALL`.
pub const CMDQ_OP_TLBI_NSNH_ALL: u8 = 0x30;
/// `CMDQ_OP_ATC_INV`.
pub const CMDQ_OP_ATC_INV: u8 = 0x40;
/// `CMDQ_OP_PRI_RESP`.
pub const CMDQ_OP_PRI_RESP: u8 = 0x41;
/// `CMDQ_OP_RESUME`.
pub const CMDQ_OP_RESUME: u8 = 0x44;
/// `CMDQ_OP_CMD_SYNC`.
pub const CMDQ_OP_CMD_SYNC: u8 = 0x46;

/// `CMDQ_0_OP`.
pub const CMDQ_0_OP: Field<u64> = Field::range(0, 8);
/// `CMDQ_0_SSV`.
pub const CMDQ_0_SSV: Field<u64> = Field::bit(11);
/// `CMDQ_PREFETCH_0_SID`.
pub const CMDQ_PREFETCH_0_SID: Field<u64> = Field::range(32, 64);
/// `CMDQ_CFGI_0_SSID`.
pub const CMDQ_CFGI_0_SSID: Field<u64> = Field::range(12, 32);
/// `CMDQ_CFGI_0_SID`.
pub const CMDQ_CFGI_0_SID: Field<u64> = Field::range(32, 64);
/// `CMDQ_CFGI_1_LEAF`.
pub const CMDQ_CFGI_1_LEAF: Field<u64> = Field::bit(0);
/// `CMDQ_CFGI_1_RANGE`.
pub const CMDQ_CFGI_1_RANGE: Field<u64> = Field::range(0, 5);
/// `CMDQ_TLBI_0_NUM`.
pub const CMDQ_TLBI_0_NUM: Field<u64> = Field::range(12, 17);
/// `CMDQ_TLBI_RANGE_NUM_MAX`.
pub const CMDQ_TLBI_RANGE_NUM_MAX: u64 = 31;
/// `CMDQ_TLBI_0_SCALE`.
pub const CMDQ_TLBI_0_SCALE: Field<u64> = Field::range(20, 26);
/// `CMDQ_TLBI_0_VMID`.
pub const CMDQ_TLBI_0_VMID: Field<u64> = Field::range(32, 48);
/// `CMDQ_TLBI_0_ASID`.
pub const CMDQ_TLBI_0_ASID: Field<u64> = Field::range(48, 64);
/// `CMDQ_TLBI_1_LEAF`.
pub const CMDQ_TLBI_1_LEAF: Field<u64> = Field::bit(0);
/// `CMDQ_TLBI_1_TTL`.
pub const CMDQ_TLBI_1_TTL: Field<u64> = Field::range(8, 10);
/// `CMDQ_TLBI_1_TG`.
pub const CMDQ_TLBI_1_TG: Field<u64> = Field::range(10, 12);
/// `CMDQ_TLBI_1_VA_MASK` (bits 63:12).
pub const CMDQ_TLBI_1_VA_MASK: u64 = !0xfff;
/// `CMDQ_TLBI_1_IPA_MASK` (bits 51:12).
pub const CMDQ_TLBI_1_IPA_MASK: u64 = 0x000f_ffff_ffff_f000;
/// `CMDQ_ATC_0_SSID`.
pub const CMDQ_ATC_0_SSID: Field<u64> = Field::range(12, 32);
/// `CMDQ_ATC_0_SID`.
pub const CMDQ_ATC_0_SID: Field<u64> = Field::range(32, 64);
/// `CMDQ_ATC_0_GLOBAL`.
pub const CMDQ_ATC_0_GLOBAL: Field<u64> = Field::bit(9);
/// `CMDQ_ATC_1_SIZE`.
pub const CMDQ_ATC_1_SIZE: Field<u64> = Field::range(0, 6);
/// `CMDQ_ATC_1_ADDR_MASK` (bits 63:12).
pub const CMDQ_ATC_1_ADDR_MASK: u64 = !0xfff;
/// `ATC_INV_SIZE_ALL`.
pub const ATC_INV_SIZE_ALL: u8 = 52;
/// `CMDQ_PRI_0_SSID`.
pub const CMDQ_PRI_0_SSID: Field<u64> = Field::range(12, 32);
/// `CMDQ_PRI_0_SID`.
pub const CMDQ_PRI_0_SID: Field<u64> = Field::range(32, 64);
/// `CMDQ_PRI_1_GRPID`.
pub const CMDQ_PRI_1_GRPID: Field<u64> = Field::range(0, 9);
/// `CMDQ_PRI_1_RESP`.
pub const CMDQ_PRI_1_RESP: Field<u64> = Field::range(12, 14);
/// `CMDQ_RESUME_0_RESP`.
pub const CMDQ_RESUME_0_RESP: Field<u64> = Field::range(12, 14);
/// `CMDQ_RESUME_0_SID`.
pub const CMDQ_RESUME_0_SID: Field<u64> = Field::range(32, 64);
/// `CMDQ_RESUME_1_STAG`.
pub const CMDQ_RESUME_1_STAG: Field<u64> = Field::range(0, 16);
/// `CMDQ_SYNC_0_CS`.
pub const CMDQ_SYNC_0_CS: Field<u64> = Field::range(12, 14);
/// `CMDQ_SYNC_0_MSH`.
pub const CMDQ_SYNC_0_MSH: Field<u64> = Field::range(22, 24);
/// `CMDQ_SYNC_0_MSIATTR`.
pub const CMDQ_SYNC_0_MSIATTR: Field<u64> = Field::range(24, 28);
/// `CMDQ_SYNC_0_MSIDATA`.
pub const CMDQ_SYNC_0_MSIDATA: Field<u64> = Field::range(32, 64);
/// `CMDQ_SYNC_1_MSIADDR_MASK` (bits 51:2).
pub const CMDQ_SYNC_1_MSIADDR_MASK: u64 = 0x000f_ffff_ffff_fffc;

/// `ARM_SMMU_SH_ISH`: inner shareable.
pub const ARM_SMMU_SH_ISH: u64 = 3;
/// `ARM_SMMU_MEMATTR_OIWB`: outer and inner write-back.
pub const ARM_SMMU_MEMATTR_OIWB: u64 = 0xf;

/// How a `CMD_SYNC` signals completion (`CMDQ_SYNC_0_CS_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncCs {
    /// `CMDQ_SYNC_0_CS_NONE`: the consumer index is the only signal.
    None = 0,
    /// `CMDQ_SYNC_0_CS_IRQ`: an MSI write (Linux's MSI polling).
    Irq = 1,
    /// `CMDQ_SYNC_0_CS_SEV`: a WFE wake-up event.
    Sev = 2,
}

/// The answer to a `PRI_RESP` (`enum pri_resp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PriResp {
    /// `PRI_RESP_DENY`.
    Deny = 0,
    /// `PRI_RESP_FAIL`.
    Fail = 1,
    /// `PRI_RESP_SUCC`.
    Succ = 2,
}

/// The answer to a stalled transaction (`CMDQ_RESUME_0_RESP_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResumeResp {
    /// `CMDQ_RESUME_0_RESP_TERM`: terminate with an abort.
    Term = 0,
    /// `CMDQ_RESUME_0_RESP_RETRY`: retry the translation.
    Retry = 1,
    /// `CMDQ_RESUME_0_RESP_ABORT`: abort silently.
    Abort = 2,
}

/// One 16-byte command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Cmd(pub [u64; CMDQ_ENT_DWORDS]);

impl Cmd {
    /// `arm_smmu_make_cmd_op()`: a command with only its opcode.
    #[inline]
    #[must_use]
    pub const fn op(op: u8) -> Self {
        Self([prep(CMDQ_0_OP, op as u64), 0])
    }

    /// `arm_smmu_make_cmd_cfgi_all()`: invalidate every cached STE and CD
    /// (`CFGI_ALL` with `Range = 31`).
    #[inline]
    #[must_use]
    pub const fn cfgi_all() -> Self {
        let c = Self::op(CMDQ_OP_CFGI_ALL);
        Self([c.0[0], prep(CMDQ_CFGI_1_RANGE, 31)])
    }

    /// `arm_smmu_make_cmd_prefetch_cfg()`.
    #[inline]
    #[must_use]
    pub const fn prefetch_cfg(sid: u32) -> Self {
        let c = Self::op(CMDQ_OP_PREFETCH_CFG);
        Self([c.0[0] | prep(CMDQ_PREFETCH_0_SID, sid as u64), 0])
    }

    /// `arm_smmu_make_cmd_cfgi_ste()`.
    #[inline]
    #[must_use]
    pub const fn cfgi_ste(sid: u32, leaf: bool) -> Self {
        let c = Self::op(CMDQ_OP_CFGI_STE);
        Self([
            c.0[0] | prep(CMDQ_CFGI_0_SID, sid as u64),
            prep(CMDQ_CFGI_1_LEAF, leaf as u64),
        ])
    }

    /// `arm_smmu_make_cmd_cfgi_cd()`.
    #[inline]
    #[must_use]
    pub const fn cfgi_cd(sid: u32, ssid: u32, leaf: bool) -> Self {
        let c = Self::op(CMDQ_OP_CFGI_CD);
        Self([
            c.0[0] | prep(CMDQ_CFGI_0_SID, sid as u64) | prep(CMDQ_CFGI_0_SSID, ssid as u64),
            prep(CMDQ_CFGI_1_LEAF, leaf as u64),
        ])
    }

    /// `CFGI_CD_ALL` for one stream.
    #[inline]
    #[must_use]
    pub const fn cfgi_cd_all(sid: u32) -> Self {
        let c = Self::op(CMDQ_OP_CFGI_CD_ALL);
        Self([c.0[0] | prep(CMDQ_CFGI_0_SID, sid as u64), 0])
    }

    /// `arm_smmu_make_cmd_resume()`.
    #[inline]
    #[must_use]
    pub const fn resume(sid: u32, stag: u16, resp: ResumeResp) -> Self {
        let c = Self::op(CMDQ_OP_RESUME);
        Self([
            c.0[0] | prep(CMDQ_RESUME_0_SID, sid as u64) | prep(CMDQ_RESUME_0_RESP, resp as u64),
            prep(CMDQ_RESUME_1_STAG, stag as u64),
        ])
    }

    /// `arm_smmu_make_cmd_pri_resp()`.
    #[inline]
    #[must_use]
    pub const fn pri_resp(sid: u32, ssid: Option<u32>, grpid: u16, resp: PriResp) -> Self {
        let c = Self::op(CMDQ_OP_PRI_RESP);
        let (ssv, ssid) = match ssid {
            Some(s) => (1, s),
            None => (0, 0),
        };
        Self([
            c.0[0]
                | prep(CMDQ_0_SSV, ssv)
                | prep(CMDQ_PRI_0_SID, sid as u64)
                | prep(CMDQ_PRI_0_SSID, ssid as u64),
            prep(CMDQ_PRI_1_GRPID, grpid as u64) | prep(CMDQ_PRI_1_RESP, resp as u64),
        ])
    }

    /// `arm_smmu_make_cmd_atc_inv()`: invalidate `2^size` pages of the
    /// endpoint's ATC at `addr` (`ssid` `None` for the stream's
    /// non-PASID traffic).
    #[inline]
    #[must_use]
    pub const fn atc_inv(sid: u32, ssid: Option<u32>, addr: u64, size: u8) -> Self {
        let c = Self::op(CMDQ_OP_ATC_INV);
        let (ssv, ssid) = match ssid {
            Some(s) => (1, s),
            None => (0, 0),
        };
        Self([
            c.0[0]
                | prep(CMDQ_0_SSV, ssv)
                | prep(CMDQ_ATC_0_SSID, ssid as u64)
                | prep(CMDQ_ATC_0_SID, sid as u64),
            prep(CMDQ_ATC_1_SIZE, size as u64) | (addr & CMDQ_ATC_1_ADDR_MASK),
        ])
    }

    /// `arm_smmu_make_cmd_atc_inv_all()`.
    #[inline]
    #[must_use]
    pub const fn atc_inv_all(sid: u32, ssid: Option<u32>) -> Self {
        Self::atc_inv(sid, ssid, 0, ATC_INV_SIZE_ALL)
    }

    /// `arm_smmu_make_cmd_sync()`: inner-shareable, write-back MSI
    /// attributes as Linux sets them; `msiaddr` matters only with
    /// [`SyncCs::Irq`].
    #[inline]
    #[must_use]
    pub const fn sync(cs: SyncCs, msiaddr: u64) -> Self {
        let c = Self::op(CMDQ_OP_CMD_SYNC);
        Self([
            c.0[0]
                | prep(CMDQ_SYNC_0_CS, cs as u64)
                | prep(CMDQ_SYNC_0_MSH, ARM_SMMU_SH_ISH)
                | prep(CMDQ_SYNC_0_MSIATTR, ARM_SMMU_MEMATTR_OIWB),
            msiaddr & CMDQ_SYNC_1_MSIADDR_MASK,
        ])
    }

    /// `arm_smmu_make_cmd_tlbi()`: an un-sized TLBI (`NH_ASID`, `NH_ALL`,
    /// `S12_VMALL`, `EL2_ASID`, ...) with its ASID and VMID.
    #[inline]
    #[must_use]
    pub const fn tlbi(op: u8, asid: u16, vmid: u16) -> Self {
        let c = Self::op(op);
        Self([
            c.0[0] | prep(CMDQ_TLBI_0_ASID, asid as u64) | prep(CMDQ_TLBI_0_VMID, vmid as u64),
            0,
        ])
    }

    /// A sized TLBI by address (`NH_VA`, `EL2_VA`, `S2_IPA`):
    /// `arm_smmu_make_cmd_tlbi()` plus the per-range fields
    /// `arm_smmu_tlbi_add_range_cmd()` fills (`NUM`, `SCALE`, `LEAF`,
    /// `TTL`, `TG`, address).
    #[inline]
    #[must_use]
    pub const fn tlbi_va(op: u8, asid: u16, vmid: u16, va: Va) -> Self {
        let c = Self::tlbi(op, asid, vmid);
        let addr_mask = if op == CMDQ_OP_TLBI_S2_IPA {
            CMDQ_TLBI_1_IPA_MASK
        } else {
            CMDQ_TLBI_1_VA_MASK
        };
        Self([
            c.0[0]
                | prep(CMDQ_TLBI_0_NUM, va.num as u64)
                | prep(CMDQ_TLBI_0_SCALE, va.scale as u64),
            prep(CMDQ_TLBI_1_LEAF, va.leaf as u64)
                | prep(CMDQ_TLBI_1_TTL, va.ttl as u64)
                | prep(CMDQ_TLBI_1_TG, va.tg as u64)
                | (va.addr & addr_mask),
        ])
    }

    /// The opcode (`CMDQ_0_OP`).
    #[inline(always)]
    #[must_use]
    pub const fn opcode(&self) -> u8 {
        get(CMDQ_0_OP, self.0[0]) as u8
    }

    /// The stream id of a `CFGI_*`, `PREFETCH_CFG`, `ATC_INV`, `PRI_RESP`
    /// or `RESUME` (all at bits 63:32 of the first qword).
    #[inline(always)]
    #[must_use]
    pub const fn sid(&self) -> u32 {
        get(CMDQ_CFGI_0_SID, self.0[0]) as u32
    }

    /// The substream id of a `CFGI_CD`, `ATC_INV` or `PRI_RESP`.
    #[inline(always)]
    #[must_use]
    pub const fn ssid(&self) -> u32 {
        get(CMDQ_CFGI_0_SSID, self.0[0]) as u32
    }

    /// The `Leaf` bit of a `CFGI_STE`/`CFGI_CD`/`TLBI_*_VA`.
    #[inline(always)]
    #[must_use]
    pub const fn leaf(&self) -> bool {
        get(CMDQ_CFGI_1_LEAF, self.0[1]) != 0
    }

    /// The ASID of a TLBI.
    #[inline(always)]
    #[must_use]
    pub const fn asid(&self) -> u16 {
        get(CMDQ_TLBI_0_ASID, self.0[0]) as u16
    }

    /// The VMID of a TLBI.
    #[inline(always)]
    #[must_use]
    pub const fn vmid(&self) -> u16 {
        get(CMDQ_TLBI_0_VMID, self.0[0]) as u16
    }

    /// The address and range fields of a sized TLBI.
    #[inline]
    #[must_use]
    pub const fn va(&self) -> Va {
        Va {
            addr: self.0[1] & CMDQ_TLBI_1_VA_MASK,
            leaf: get(CMDQ_TLBI_1_LEAF, self.0[1]) != 0,
            ttl: get(CMDQ_TLBI_1_TTL, self.0[1]) as u8,
            tg: get(CMDQ_TLBI_1_TG, self.0[1]) as u8,
            num: get(CMDQ_TLBI_0_NUM, self.0[0]) as u8,
            scale: get(CMDQ_TLBI_0_SCALE, self.0[0]) as u8,
        }
    }

    /// The completion signal of a `CMD_SYNC`.
    #[inline(always)]
    #[must_use]
    pub const fn sync_cs(&self) -> u8 {
        get(CMDQ_SYNC_0_CS, self.0[0]) as u8
    }

    /// The 16 bytes the queue holds.
    #[inline]
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[..8].copy_from_slice(&self.0[0].to_le_bytes());
        b[8..].copy_from_slice(&self.0[1].to_le_bytes());
        b
    }

    /// A command read back from the queue.
    #[inline]
    #[must_use]
    pub fn from_bytes(b: &[u8; 16]) -> Self {
        let mut lo = [0u8; 8];
        let mut hi = [0u8; 8];
        lo.copy_from_slice(&b[..8]);
        hi.copy_from_slice(&b[8..]);
        Self([u64::from_le_bytes(lo), u64::from_le_bytes(hi)])
    }

    /// Linux's name for the opcode, for logs and traces.
    #[must_use]
    pub const fn name(&self) -> &'static str {
        match self.opcode() {
            CMDQ_OP_PREFETCH_CFG => "PREFETCH_CFG",
            CMDQ_OP_CFGI_STE => "CFGI_STE",
            CMDQ_OP_CFGI_ALL => "CFGI_ALL",
            CMDQ_OP_CFGI_CD => "CFGI_CD",
            CMDQ_OP_CFGI_CD_ALL => "CFGI_CD_ALL",
            CMDQ_OP_TLBI_NH_ALL => "TLBI_NH_ALL",
            CMDQ_OP_TLBI_NH_ASID => "TLBI_NH_ASID",
            CMDQ_OP_TLBI_NH_VA => "TLBI_NH_VA",
            CMDQ_OP_TLBI_NH_VAA => "TLBI_NH_VAA",
            CMDQ_OP_TLBI_EL2_ALL => "TLBI_EL2_ALL",
            CMDQ_OP_TLBI_EL2_ASID => "TLBI_EL2_ASID",
            CMDQ_OP_TLBI_EL2_VA => "TLBI_EL2_VA",
            CMDQ_OP_TLBI_S12_VMALL => "TLBI_S12_VMALL",
            CMDQ_OP_TLBI_S2_IPA => "TLBI_S2_IPA",
            CMDQ_OP_TLBI_NSNH_ALL => "TLBI_NSNH_ALL",
            CMDQ_OP_ATC_INV => "ATC_INV",
            CMDQ_OP_PRI_RESP => "PRI_RESP",
            CMDQ_OP_RESUME => "RESUME",
            CMDQ_OP_CMD_SYNC => "CMD_SYNC",
            _ => "UNKNOWN",
        }
    }

    /// Does the Tegra264 erratum ask for this command to be issued twice
    /// (`arm_smmu_erratum_cmd_needs_repeating()`: `CFGI_*` and `TLBI_*`,
    /// opcodes `CFGI_STE..ATC_INV`)?
    #[inline]
    #[must_use]
    pub const fn is_cfgi_or_tlbi(&self) -> bool {
        let op = self.opcode();
        op >= CMDQ_OP_CFGI_STE && op < CMDQ_OP_ATC_INV
    }
}

/// The per-range fields of a sized TLBI.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Va {
    /// The (granule-aligned) start address.
    pub addr: u64,
    /// `LEAF`: only last-level entries changed.
    pub leaf: bool,
    /// `TTL`: the level of the leaf entries, a hint (0 = unknown).
    pub ttl: u8,
    /// `TG`: the translation granule of a range invalidation (0 = not a
    /// range; 1 = 4K, 2 = 16K, 3 = 64K).
    pub tg: u8,
    /// `NUM`: `(NUM + 1) * 2^SCALE` granules.
    pub num: u8,
    /// `SCALE`.
    pub scale: u8,
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_layouts() {
        // CMD_SYNC with CS=SEV, MSH=ISH, MSIATTR=OIWB.
        let s = Cmd::sync(SyncCs::Sev, 0);
        assert_eq!(s.0[0], 0x46 | (2 << 12) | (3 << 22) | (0xf << 24));
        assert_eq!(s.name(), "CMD_SYNC");
        assert_eq!(Cmd::cfgi_all().0, [0x4, 31]);
        assert_eq!(Cmd::cfgi_ste(0x10, true).0, [0x3 | (0x10 << 32), 1]);
        assert_eq!(Cmd::tlbi(CMDQ_OP_TLBI_NH_ASID, 7, 0).0[0], 0x11 | (7 << 48));
        assert!(Cmd::tlbi(CMDQ_OP_TLBI_NH_VA, 1, 0).is_cfgi_or_tlbi());
        assert!(!Cmd::sync(SyncCs::None, 0).is_cfgi_or_tlbi());
        assert!(!Cmd::prefetch_cfg(1).is_cfgi_or_tlbi());
    }

    proptest! {
        #[test]
        fn fields_round_trip(sid in any::<u32>(), ssid in 0u32..(1 << 20), leaf in any::<bool>(),
                             asid in any::<u16>(), vmid in any::<u16>(), addr in any::<u64>(),
                             ttl in 0u8..4, tg in 0u8..4, num in 0u8..32, scale in 0u8..64) {
            let c = Cmd::cfgi_cd(sid, ssid, leaf);
            prop_assert_eq!((c.opcode(), c.sid(), c.ssid(), c.leaf()), (CMDQ_OP_CFGI_CD, sid, ssid, leaf));
            let va = Va { addr: addr & CMDQ_TLBI_1_VA_MASK, leaf, ttl, tg, num, scale };
            let t = Cmd::tlbi_va(CMDQ_OP_TLBI_NH_VA, asid, vmid, va);
            prop_assert_eq!((t.asid(), t.vmid(), t.va()), (asid, vmid, va));
            prop_assert_eq!(Cmd::from_bytes(&t.to_bytes()), t);
        }
    }
}
