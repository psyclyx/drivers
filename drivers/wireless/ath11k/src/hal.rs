//! The HAL SRNG layout of the Copy Engine rings (`hal.c`): where each
//! CE ring's registers are, which ring id it has, which shadow register
//! (if any) carries its head/tail pointer, and the register program
//! `ath11k_hal_srng_src_hw_init()` / `_dst_hw_init()` /
//! `ath11k_hal_ce_dst_setup()` write — all pure functions of the chip row
//! and the ring's parameters, so the model and the tests read the same
//! numbers the driver writes.

use crate::quirks::{Chip, Family, HwRev};
use crate::regs::soc;
use crate::regs::srng::{self, misc};

/// `HAL_SHADOW_NUM_REGS` (ath11k).
pub const SHADOW_NUM_REGS: usize = 36;
/// `HAL_SHADOW_NUM_REGS_MAX` (ath12k).
pub const SHADOW_NUM_REGS_MAX: usize = 40;

/// The shadow registers a family has.
#[must_use]
pub const fn shadow_num_regs(family: Family) -> usize {
    match family {
        Family::Ath11k => SHADOW_NUM_REGS,
        Family::Ath12k | Family::Cnss => SHADOW_NUM_REGS_MAX,
    }
}

/// The three SRNG types a CE pipe uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CeRing {
    /// `HAL_CE_SRC`: host → target descriptors (source direction).
    Src,
    /// `HAL_CE_DST`: receive buffers the host posts (source direction).
    Dst,
    /// `HAL_CE_DST_STATUS`: what the target filled (destination direction).
    Status,
}

impl CeRing {
    /// `entry_size` in dwords.
    #[must_use]
    pub const fn entry_dwords(self) -> u32 {
        match self {
            Self::Src | Self::Status => 4,
            Self::Dst => 2,
        }
    }
    /// `start_ring_id` (`HAL_SRNG_RING_ID_CE0_SRC` = 32, `_DST` = 56,
    /// `_DST_STATUS` = 80).
    #[must_use]
    pub const fn start_ring_id(self) -> u8 {
        match self {
            Self::Src => 32,
            Self::Dst => 56,
            Self::Status => 80,
        }
    }
    /// Is the host the producer (`HAL_SRNG_DIR_SRC`)?
    #[must_use]
    pub const fn host_produces(self) -> bool {
        !matches!(self, Self::Status)
    }
    /// `max_size` (`HAL_CE_*_RING_BASE_MSB_RING_SIZE`, dwords).
    #[must_use]
    pub const fn max_size(self) -> u32 {
        0xffff
    }
}

/// The ring id of CE `ce`'s ring of type `kind` in ath11k's numbering
/// (what errors name a ring by).
#[must_use]
pub const fn ring_id(kind: CeRing, ce: u8) -> u8 {
    kind.start_ring_id() + ce
}

/// The ring id `family` programs into the ring's `RING_ID` register:
/// ath12k numbers its CE rings from `HAL_SRNG_RING_ID_CE0_SRC` = 64,
/// `_DST` = 81, `_DST_STATUS` = 100.
#[must_use]
pub const fn ring_id_for(family: Family, kind: CeRing, ce: u8) -> u8 {
    match family {
        Family::Ath11k => ring_id(kind, ce),
        Family::Ath12k | Family::Cnss => {
            (match kind {
                CeRing::Src => 64,
                CeRing::Dst => 81,
                CeRing::Status => 100,
            }) + ce
        }
    }
}

/// The two register groups of a CE ring, as SoC addresses:
/// `(R0 base, R2 base)` (`ath11k_hal_srng_create_config()`;
/// `ATH11K_CE_OFFSET` is zero on PCIe).
#[must_use]
pub const fn ce_ring_regs(chip: &Chip, kind: CeRing, ce: u8) -> (u32, u32) {
    let stride = chip.regs.ce_stride() * ce as u32;
    let (block, r0, r2) = match kind {
        CeRing::Src => (chip.regs.ce0_src, 0, srng::CE_DST_RING_HP),
        CeRing::Dst => (chip.regs.ce0_dst, 0, srng::CE_DST_RING_HP),
        CeRing::Status => (
            chip.regs.ce0_dst,
            srng::CE_DST_STATUS_RING_BASE_LSB,
            srng::CE_DST_STATUS_RING_HP,
        ),
    };
    (block + r0 + stride, block + r2 + stride)
}

/// The register the host moves for a ring: the head pointer of a source
/// ring, the tail pointer of a destination ring (SoC address).
#[must_use]
pub const fn ce_pointer_reg(chip: &Chip, kind: CeRing, ce: u8) -> u32 {
    let (_, r2) = ce_ring_regs(chip, kind, ce);
    if kind.host_produces() {
        r2
    } else {
        r2 + srng::HP_TO_TP
    }
}

/// The shadow-register assignment of `ath11k_ce_get_shadow_config()` (and
/// ath12k's): every non-CE UMAC ring first (`ath11k_hal_srng_shadow_config()`),
/// then each pipe's CE source ring, destination ring and status ring in
/// pipe order. `addrs[i]` is the target register shadow `i` stands for; this
/// list is what `QMI_WLANFW_WLAN_CFG_REQ` sends as `shadow_reg_v2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShadowPlan {
    addrs: [u32; SHADOW_NUM_REGS_MAX],
    len: usize,
    /// Index of the first CE entry.
    ce_start: usize,
    /// The family's shadow register count.
    max: usize,
}

/// One non-CE ring type: `(R2 target of ring 0, stride, rings, destination?)`.
type NonCe = (u32, u32, u32, bool);

/// The non-CE rings of `hw_srng_config_template` in order, as `(R2
/// target of ring 0, stride, rings, destination?)`.
const fn non_ce(chip: &Chip) -> [NonCe; 11] {
    let r = chip.regs;
    let reo = soc::HAL_SEQ_WCSS_UMAC_REO_REG;
    let tcl = soc::HAL_SEQ_WCSS_UMAC_TCL_REG;
    let wbm = soc::HAL_SEQ_WCSS_UMAC_WBM_REG;
    [
        (
            reo + r.reo1_ring_hp,
            r.reo2_ring_hp - r.reo1_ring_hp,
            4,
            true,
        ), // REO_DST
        (reo + r.reo_tcl_ring_hp, 0, 1, true),  // REO_EXCEPTION
        (reo + r.sw2reo_ring_hp, 0, 1, false),  // REO_REINJECT
        (reo + r.reo_cmd_ring_hp, 0, 1, false), // REO_CMD
        (reo + r.reo_status_hp, 0, 1, true),    // REO_STATUS
        (tcl + 0x2000, 0x8, 3, false),          // TCL_DATA (HAL_TCL1_RING_HP)
        (tcl + 0x2018, 0, 1, false),            // TCL_CMD (HAL_TCL_RING_HP)
        (tcl + 0x2030, 0, 1, true),             // TCL_STATUS
        (wbm + 0x30b0, 0, 1, false),            // WBM_IDLE_LINK
        (wbm + 0x3018, 0, 1, false),            // SW2WBM_RELEASE
        (wbm + 0x30c0, 0x8, 5, true),           // WBM2SW_RELEASE
    ]
}

/// ath12k WCN7850's UMAC non-CE rings in `enum hal_ring_type` order, as
/// `ath12k_hal_srng_create_config_wcn7850()` leaves the template
/// (`HAL_REO_REINJECT` and `HAL_SW2WBM_RELEASE` cut to one ring,
/// `HAL_TCL_DATA` to five; DMAC/PMAC rings are not shadowed), with the R2
/// offsets of `wifi7/hal.h`.
const WCN7850_NON_CE: [NonCe; 11] = {
    const REO: u32 = 0x00a3_8000; // HAL_SEQ_WCSS_UMAC_REO_REG
    const TCL: u32 = 0x00a4_4000; // HAL_SEQ_WCSS_UMAC_TCL_REG
    const WBM: u32 = 0x00a3_4000; // HAL_SEQ_WCSS_UMAC_WBM_REG
    [
        (REO + 0x3048, 0x8, 8, true),  // REO_DST: HAL_REO1_RING_HP, 8 rings
        (REO + 0x3088, 0, 1, true),    // REO_EXCEPTION: HAL_REO_SW0_RING_HP
        (REO + 0x3028, 0, 1, false),   // REO_REINJECT: HAL_SW2REO_RING_HP
        (REO + 0x3020, 0, 1, false),   // REO_CMD: HAL_REO_CMD_HP
        (REO + 0x30a8, 0, 1, true),    // REO_STATUS: HAL_REO_STATUS_HP
        (TCL + 0x2000, 0x8, 5, false), // TCL_DATA: HAL_TCL1_RING_HP
        (TCL + 0x2028, 0, 1, false),   // TCL_CMD: HAL_TCL_RING_HP
        (TCL + 0x2048, 0, 1, true),    // TCL_STATUS: HAL_TCL_STATUS_RING_HP
        (WBM + 0x30b8, 0, 1, false),   // WBM_IDLE_LINK: HAL_WBM_IDLE_LINK_RING_HP
        (WBM + 0x3010, 0, 1, false),   // SW2WBM_RELEASE: HAL_WBM_SW_RELEASE_RING_HP
        (WBM + 0x30c8, 0x8, 8, true),  // WBM2SW_RELEASE: HAL_WBM0_RELEASE_RING_HP
    ]
};

impl ShadowPlan {
    /// The plan for `chip`; `None` when the chip has no shadow registers,
    /// or (QCN9274) its non-CE layout is not
    /// tabled, or the rings outnumber the shadow registers.
    #[must_use]
    pub fn for_chip(chip: &Chip) -> Option<Self> {
        if !chip.supports_shadow_regs {
            return None;
        }
        let non_ce = match (chip.family, chip.rev) {
            (Family::Ath11k, _) => non_ce(chip),
            // ath12k_hal_srng_create_config_qcc2072() changes entry sizes
            // only; hal_peach.c's R2 pointers are at the same addresses.
            (_, HwRev::Wcn7850Hw20 | HwRev::Qcc2072Hw10 | HwRev::PeachHw20) => WCN7850_NON_CE,
            (Family::Ath12k | Family::Cnss, _) => return None,
        };
        let mut p = Self {
            addrs: [0; SHADOW_NUM_REGS_MAX],
            len: 0,
            ce_start: 0,
            max: shadow_num_regs(chip.family),
        };
        for (base, stride, rings, dst) in non_ce {
            for n in 0..rings {
                p.push(base + stride * n + if dst { srng::HP_TO_TP } else { 0 })?;
            }
        }
        p.ce_start = p.len;
        for (ce, a) in chip.host_ce.iter().enumerate() {
            let ce = ce as u8;
            if a.src_nentries != 0 {
                p.push(ce_pointer_reg(chip, CeRing::Src, ce))?;
            }
            if a.dest_nentries != 0 {
                p.push(ce_pointer_reg(chip, CeRing::Dst, ce))?;
                p.push(ce_pointer_reg(chip, CeRing::Status, ce))?;
            }
        }
        Some(p)
    }

    fn push(&mut self, a: u32) -> Option<()> {
        if self.len >= self.max {
            return None;
        }
        *self.addrs.get_mut(self.len)? = a;
        self.len += 1;
        Some(())
    }

    /// The target registers, in shadow order.
    #[must_use]
    pub fn addrs(&self) -> &[u32] {
        &self.addrs[..self.len]
    }

    /// The shadow index standing for target register `reg`.
    #[must_use]
    pub fn index_of(&self, reg: u32) -> Option<usize> {
        self.addrs().iter().position(|&a| a == reg)
    }

    /// The BAR offset of shadow register `i` (`HAL_SHADOW_REG(ab, i)`).
    #[must_use]
    pub const fn bar_offset(chip: &Chip, i: usize) -> u32 {
        chip.regs.shadow_base + 4 * i as u32
    }
}

/// What a CE ring is set up with (`struct hal_srng_params` as
/// `ath11k_ce_init_ring()` fills it).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingParams {
    /// Which ring.
    pub kind: CeRing,
    /// The pipe.
    pub ce: u8,
    /// Bus address of entry 0.
    pub base: u64,
    /// Entries (a power of two).
    pub entries: u32,
    /// Where the device writes its pointer (`hal->rdp` slot of the ring).
    pub ptr_addr: u64,
    /// MSI address and data, when the pipe interrupts.
    pub msi: Option<(u64, u32)>,
    /// `intr_batch_cntr_thres_entries`.
    pub batch: u32,
    /// `intr_timer_thres_us`.
    pub timer_us: u32,
    /// `low_threshold` in entries, when `HAL_SRNG_FLAGS_LOW_THRESH_INTR_EN`.
    pub low_threshold: Option<u32>,
    /// `max_buffer_len` (CE destination rings).
    pub max_buffer_len: u16,
}

impl RingParams {
    /// `ath11k_ce_init_ring()`'s choices for `kind` on a pipe that does or
    /// does not interrupt.
    #[must_use]
    pub const fn for_ce(
        kind: CeRing,
        ce: u8,
        base: u64,
        entries: u32,
        ptr_addr: u64,
        msi: Option<(u64, u32)>,
        src_sz_max: u32,
    ) -> Self {
        let intr = msi.is_some();
        let (batch, timer_us, low_threshold) = match (kind, intr) {
            (CeRing::Src, true) => (1, 0, None),
            (CeRing::Dst, true) => (0, 1024, Some(entries - 3)),
            (CeRing::Status, true) => (1, 0x1000, None),
            _ => (0, 0, None),
        };
        Self {
            kind,
            ce,
            base,
            entries,
            ptr_addr,
            msi,
            batch,
            timer_us,
            low_threshold,
            max_buffer_len: src_sz_max as u16,
        }
    }
}

/// One register write of a ring's setup program.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Write `value` to SoC address `reg`.
    Write {
        /// SoC address.
        reg: u32,
        /// Value.
        value: u32,
    },
    /// Read-modify-write `reg`: keep the bits outside `mask`, set `value`.
    Modify {
        /// SoC address.
        reg: u32,
        /// Field mask.
        mask: u32,
        /// Field value (already shifted).
        value: u32,
    },
}

/// At most this many steps per ring.
pub const MAX_STEPS: usize = 16;

/// The register program for one CE ring (`ath11k_hal_srng_hw_init()` and,
/// for a destination ring, `ath11k_hal_ce_dst_setup()`). The caller zeroes
/// the ring memory and the pointer word first.
#[must_use]
pub fn hw_init(chip: &Chip, p: &RingParams) -> ([Step; MAX_STEPS], usize) {
    let mut out = [Step::Write { reg: 0, value: 0 }; MAX_STEPS];
    let mut n = 0;
    let mut w = |reg: u32, value: u32| {
        out[n] = Step::Write { reg, value };
        n += 1;
    };
    let (r0, r2) = ce_ring_regs(chip, p.kind, p.ce);
    let e = p.kind.entry_dwords();
    let size = e * p.entries;
    let lo = |a: u64| a as u32;
    let hi8 = |a: u64| (a >> 32) as u32 & 0xff;
    if let Some((addr, data)) = p.msi {
        w(r0 + srng::src::MSI1_BASE_LSB, lo(addr));
        w(r0 + srng::src::MSI1_BASE_MSB, hi8(addr) | srng::MSI1_ENABLE);
        w(r0 + srng::src::MSI1_DATA, data);
    }
    w(r0 + srng::src::BASE_LSB, lo(p.base));
    w(
        r0 + srng::src::BASE_MSB,
        hi8(p.base) | (size & 0xf_ffff) << 8,
    );
    let batch = (p.batch * e) & 0x7fff;
    if p.kind.host_produces() {
        w(r0 + srng::src::ID, e);
        w(
            r0 + srng::src::CONSR_INT_SETUP_IX0,
            (p.timer_us & 0xffff) << 16 | batch,
        );
        w(
            r0 + srng::src::CONSR_INT_SETUP_IX1,
            p.low_threshold.map_or(0, |t| (t * e) & 0xffff),
        );
        w(r0 + srng::src::TP_ADDR_LSB, lo(p.ptr_addr));
        w(r0 + srng::src::TP_ADDR_MSB, (p.ptr_addr >> 32) as u32);
        w(r2, 0);
        w(r2 + srng::src::TP, 0);
        w(
            r0 + srng::src::MISC,
            misc::MSI_LOOPCNT_DISABLE | misc::SRNG_ENABLE,
        );
    } else {
        w(
            r0 + srng::dst::ID,
            (ring_id_for(chip.family, p.kind, p.ce) as u32) << 8 | e,
        );
        w(
            r0 + srng::dst::PRODUCER_INT_SETUP,
            ((p.timer_us >> 3) & 0xffff) << 16 | batch,
        );
        w(r0 + srng::dst::HP_ADDR_LSB, lo(p.ptr_addr));
        w(r0 + srng::dst::HP_ADDR_MSB, (p.ptr_addr >> 32) as u32);
        w(r2, 0);
        w(r2 + srng::dst::TP, 0);
        w(r0 + srng::dst::MISC, misc::SRNG_ENABLE);
    }
    if p.kind == CeRing::Dst {
        let (dst_r0, _) = ce_ring_regs(chip, CeRing::Dst, p.ce);
        out[n] = Step::Modify {
            reg: dst_r0 + srng::CE_DST_RING_CTRL,
            mask: 0xffff,
            value: p.max_buffer_len as u32,
        };
        n += 1;
    }
    (out, n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{HwRev, chip};

    #[test]
    fn qca6390_shadow_plan() {
        let c = chip(HwRev::Qca6390Hw20);
        let p = ShadowPlan::for_chip(c).unwrap();
        // 20 non-CE rings, then CE0 src, CE1 dst+status, CE2 dst+status,
        // CE3 src, CE4 src, CE5 dst+status, CE7 src.
        assert_eq!(p.addrs().len(), 20 + 10);
        assert_eq!(p.addrs()[0], 0x00a3_8000 + 0x3030 + 4);
        assert_eq!(p.index_of(ce_pointer_reg(c, CeRing::Src, 0)), Some(20));
        assert_eq!(p.index_of(ce_pointer_reg(c, CeRing::Status, 1)), Some(22));
        assert_eq!(
            ce_pointer_reg(c, CeRing::Src, 3),
            0x00a0_0000 + 3 * 0x2000 + 0x400
        );
        assert_eq!(
            ce_pointer_reg(c, CeRing::Status, 1),
            0x00a0_1000 + 0x2000 + 0x408 + 4
        );
        assert!(ShadowPlan::for_chip(chip(HwRev::Qcn9074Hw10)).is_none());
        assert_eq!(ShadowPlan::bar_offset(c, 20), 0x8fc + 80);
    }

    #[test]
    fn wcn7850_shadow_plan() {
        let c = chip(HwRev::Wcn7850Hw20);
        let p = ShadowPlan::for_chip(c).unwrap();
        // 29 UMAC non-CE rings (REO_DST ×8, REO_EXCEPTION, REO_REINJECT,
        // REO_CMD, REO_STATUS, TCL_DATA ×5, TCL_CMD, TCL_STATUS,
        // WBM_IDLE_LINK, SW2WBM_RELEASE, WBM2SW_RELEASE ×8), then 7 CE.
        assert_eq!(p.addrs().len(), 29 + 7);
        assert_eq!(p.addrs()[0], 0x00a3_8000 + 0x3048 + 4);
        assert_eq!(p.addrs()[8], 0x00a3_8000 + 0x3088 + 4);
        assert_eq!(p.addrs()[12], 0x00a4_4000 + 0x2000);
        assert_eq!(p.addrs()[13], 0x00a4_4000 + 0x2008);
        assert_eq!(p.addrs()[28], 0x00a3_4000 + 0x30c8 + 7 * 8 + 4);
        assert_eq!(p.index_of(ce_pointer_reg(c, CeRing::Src, 0)), Some(29));
        assert_eq!(p.index_of(ce_pointer_reg(c, CeRing::Status, 2)), Some(33));
        // QCN9274 has none; ath12k numbers its CE rings from 64/81/100.
        assert!(ShadowPlan::for_chip(chip(HwRev::Qcn9274Hw20)).is_none());
        assert_eq!(ring_id_for(Family::Ath12k, CeRing::Status, 1), 101);
        assert_eq!(ring_id_for(Family::Ath11k, CeRing::Status, 1), 81);
    }

    #[test]
    fn src_ring_program() {
        let c = chip(HwRev::Qcn9074Hw10);
        let p = RingParams::for_ce(CeRing::Src, 0, 0x1_2345_6000, 16, 0x8000, None, 2048);
        let (s, n) = hw_init(c, &p);
        let base = 0x01b8_0000;
        assert_eq!(
            s[0],
            Step::Write {
                reg: base,
                value: 0x2345_6000
            }
        );
        assert_eq!(
            s[1],
            Step::Write {
                reg: base + 4,
                value: 0x01 | (64 << 8)
            }
        );
        assert_eq!(
            s[n - 1],
            Step::Write {
                reg: base + 0x10,
                value: 0x42
            }
        );
    }
}
