//! The slices of Canoe (SM8850).
//! linux: `canoe_data`, `canoe2_data` and `canoe3_data` of the phone's
//! llcc-qcom.c, use numbers from include/linux/soc/qcom/llcc-qcom.h.
//! Mainline's `kaanapali_data` differs in four rows and has one table for
//! all fuses. This crate follows the phone.
use crate::{Flags, Slice};

/// Numbers of the uses, as a client's device tree or driver names them.
pub mod usecase {
    /// `LLCC_CPUSS`.
    pub const CPUSS: u16 = 1;
    /// `LLCC_VIDSC0`.
    pub const VIDSC0: u16 = 2;
    /// `LLCC_AUDIO`.
    pub const AUDIO: u16 = 6;
    /// `LLCC_MDMHPGRW`.
    pub const MDMHPGRW: u16 = 7;
    /// `LLCC_CMPT`.
    pub const CMPT: u16 = 10;
    /// `LLCC_GPUHTW`.
    pub const GPUHTW: u16 = 11;
    /// `LLCC_GPU`.
    pub const GPU: u16 = 12;
    /// `LLCC_MMUHWT`.
    pub const MMUHWT: u16 = 13;
    /// `LLCC_DISP`.
    pub const DISP: u16 = 16;
    /// `LLCC_MDMHPFX`.
    pub const MDMHPFX: u16 = 20;
    /// `LLCC_MDMPNG`.
    pub const MDMPNG: u16 = 21;
    /// `LLCC_CVP`.
    pub const CVP: u16 = 28;
    /// `LLCC_MODPE`.
    pub const MODPE: u16 = 29;
    /// `LLCC_WRCACHE`.
    pub const WRCACHE: u16 = 31;
    /// `LLCC_CVPFW`.
    pub const CVPFW: u16 = 32;
    /// `LLCC_CPU_MTE`.
    pub const CPU_MTE: u16 = 35;
    /// `LLCC_CMPTHCP`.
    pub const CMPTHCP: u16 = 39;
    /// `LLCC_LCPDARE`.
    pub const LCPDARE: u16 = 40;
    /// `LLCC_AENPU`.
    pub const AENPU: u16 = 45;
    /// `LLCC_ISLAND1`.
    pub const ISLAND1: u16 = 46;
    /// `LLCC_DISP_WB`.
    pub const DISP_WB: u16 = 53;
    /// `LLCC_VIDVSP`.
    pub const VIDVSP: u16 = 64;
    /// `LLCC_VIDDEC`.
    pub const VIDDEC: u16 = 70;
    /// `LLCC_CAMOFE`.
    pub const CAMOFE: u16 = 71;
    /// `LLCC_CAMRTIP`.
    pub const CAMRTIP: u16 = 72;
    /// `LLCC_CAMRTRF`.
    pub const CAMRTRF: u16 = 74;
    /// `LLCC_CAMSRTRF`.
    pub const CAMSRTRF: u16 = 75;
    /// `LLCC_VIDEO_APV`.
    pub const VIDEO_APV: u16 = 83;
    /// `LLCC_COMPUTE1`.
    pub const COMPUTE1: u16 = 87;
    /// `LLCC_CPUSS_OPP`.
    pub const CPUSS_OPP: u16 = 88;
    /// `LLCC_CPUSS_MPAM1`.
    pub const CPUSS_MPAM1: u16 = 89;
    /// `LLCC_CAM_IPE_STROV`.
    pub const CAM_IPE_STROV: u16 = 92;
    /// `LLCC_CAM_OFE_STROV`.
    pub const CAM_OFE_STROV: u16 = 93;
    /// `LLCC_CPUSS_HEU`.
    pub const CPUSS_HEU: u16 = 94;
    /// `LLCC_MDM_PNG_FIXED`.
    pub const MDM_PNG_FIXED: u16 = 100;
}
use usecase as u;

/// Every slice of this chip rolls over under capacity and respects the
/// victim priority.
const BASE: Flags = Flags::MRU_UNCAP.with(Flags::VICTIM_PRIO);

#[allow(clippy::too_many_arguments)]
const fn row(
    usecase: u16,
    id: u8,
    kib: u16,
    priority: u8,
    bonus_ways: u32,
    mode: u8,
    parent: Option<u8>,
    flags: Flags,
) -> Slice {
    Slice {
        usecase,
        id,
        kib,
        priority,
        bonus_ways,
        reserved_ways: 0,
        mode,
        parent,
        flags,
    }
}
/// The rows of a chip with all of its cache.
#[rustfmt::skip]
const WHOLE: [Slice; 35] = [
    row(u::CPUSS, 1, 5120, 1, 0xffff_ffff, 0, None, BASE.with(Flags::AT_START).with(Flags::WRITE).with(Flags::STALE)),
    row(u::VIDSC0, 2, 512, 4, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::AUDIO, 35, 512, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::MDMHPGRW, 25, 1024, 5, 0xffff_ffff, 0, None, BASE),
    row(u::CMPT, 34, 4096, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::GPUHTW, 11, 512, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::GPU, 9, 5632, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED).with(Flags::WRITE_CACHEABLE)),
    row(u::MMUHWT, 18, 768, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED).with(Flags::AT_START)),
    row(u::DISP, 16, 7168, 1, 0xffff_ffff, 2, None, BASE.with(Flags::FIXED).with(Flags::STALE)),
    row(u::MDMHPFX, 24, 1024, 5, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::MDMPNG, 27, 256, 5, 0xffff_f000, 0, None, BASE),
    row(u::CVP, 8, 800, 5, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::OVERCAP)),
    row(u::MODPE, 29, 256, 1, 0xf000_0000, 0, None, BASE.with(Flags::FIXED).with(Flags::ONE_WAY)),
    row(u::WRCACHE, 31, 512, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED).with(Flags::AT_START)),
    row(u::CVPFW, 19, 512, 5, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED)),
    row(u::CPU_MTE, 7, 256, 5, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED).with(Flags::AT_START).with(Flags::ONE_WAY)),
    row(u::CMPTHCP, 15, 256, 4, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::LCPDARE, 30, 128, 5, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED).with(Flags::AT_START).with(Flags::ONE_WAY)),
    row(u::AENPU, 3, 3072, 1, 0xffff_ffff, 2, None, BASE.with(Flags::FIXED)),
    row(u::ISLAND1, 12, 7937, 7, 0x7fff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::DISP_WB, 23, 512, 4, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::VIDVSP, 4, 256, 4, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::VIDDEC, 5, 512, 4, 0xffff_ffff, 2, Some(33), BASE.with(Flags::FIXED).with(Flags::OVERCAP)),
    row(u::CAMOFE, 33, 6144, 4, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::STALE).with(Flags::OVERCAP)),
    row(u::CAMRTIP, 13, 6144, 4, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::STALE).with(Flags::OVERCAP)),
    row(u::CAMRTRF, 10, 3584, 3, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::STALE).with(Flags::OVERCAP)),
    row(u::CAMSRTRF, 21, 6144, 1, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::STALE).with(Flags::OVERCAP)),
    row(u::VIDEO_APV, 6, 768, 4, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::COMPUTE1, 22, 4096, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED)),
    row(u::CPUSS_OPP, 32, 0, 0, 0, 0, None, BASE.with(Flags::FIXED).with(Flags::AT_START).with(Flags::WRITE)),
    row(u::CPUSS_MPAM1, 17, 2048, 1, 0xffff_ffff, 0, None, BASE.with(Flags::FIXED).with(Flags::AT_START).with(Flags::WRITE).with(Flags::STALE)),
    row(u::CAM_IPE_STROV, 14, 400, 5, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::OVERCAP)),
    row(u::CAM_OFE_STROV, 20, 400, 5, 0xffff_ffff, 0, Some(33), BASE.with(Flags::FIXED).with(Flags::OVERCAP)),
    row(u::CPUSS_HEU, 28, 0, 0, 0, 0, None, BASE.with(Flags::FIXED).with(Flags::OVERCAP)),
    row(u::MDM_PNG_FIXED, 26, 256, 5, 0xff00_0000, 0, None, BASE.with(Flags::FIXED)),
];
/// A chip with half of its ways fused off: the CPU tag slice is a plain
/// one, and the island gets the half that `ways` names.
const fn half(ways: u32) -> [Slice; 35] {
    let mut t = WHOLE;
    let fixed = BASE.with(Flags::FIXED);
    let mut i = 0;
    while i < t.len() {
        if t[i].usecase == u::CPU_MTE {
            t[i] = row(u::CPU_MTE, 7, 256, 1, u32::MAX, 0, None, fixed);
        } else if t[i].usecase == u::ISLAND1 {
            t[i] = row(u::ISLAND1, 12, 4096, 7, ways, 0, None, fixed);
        }
        i += 1;
    }
    t
}
const LOW_HALF: [Slice; 35] = half(0x0000_ffff);
const HIGH_HALF: [Slice; 35] = half(0xffff_0000);

/// The table for a chip. `fuses` is the SLC word of socinfo
/// (`PART_SLC`): ways that are missing, or zero for a whole cache.
/// linux: qcom_llcc_get_socinfo_cfg_index.
#[must_use]
pub const fn canoe(fuses: u32) -> &'static [Slice] {
    if fuses == 0 {
        &WHOLE
    } else if fuses & 0xffff_0000 != 0 {
        &LOW_HALF
    } else {
        &HIGH_HALF
    }
}
