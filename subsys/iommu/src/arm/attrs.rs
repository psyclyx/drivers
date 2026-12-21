//! ARM LPAE stage-1 control fields and memory attributes.
/// `ARM_LPAE_TCR_TG0_4K`.
pub const ARM_LPAE_TCR_TG0_4K: u8 = 0;
/// `ARM_LPAE_TCR_TG0_64K`.
pub const ARM_LPAE_TCR_TG0_64K: u8 = 1;
/// `ARM_LPAE_TCR_TG0_16K`.
pub const ARM_LPAE_TCR_TG0_16K: u8 = 2;
/// `ARM_LPAE_TCR_SH_OS`.
pub const ARM_LPAE_TCR_SH_OS: u8 = 2;
/// `ARM_LPAE_TCR_SH_IS`.
pub const ARM_LPAE_TCR_SH_IS: u8 = 3;
/// `ARM_LPAE_TCR_RGN_NC`.
pub const ARM_LPAE_TCR_RGN_NC: u8 = 0;
/// `ARM_LPAE_TCR_RGN_WBWA`.
pub const ARM_LPAE_TCR_RGN_WBWA: u8 = 1;

/// `ARM_LPAE_MAIR_ATTR_NC`.
pub const ARM_LPAE_MAIR_ATTR_NC: u64 = 0x44;
/// `ARM_LPAE_MAIR_ATTR_WBRWA`.
pub const ARM_LPAE_MAIR_ATTR_WBRWA: u64 = 0xff;
/// `ARM_LPAE_MAIR_ATTR_DEVICE`.
pub const ARM_LPAE_MAIR_ATTR_DEVICE: u64 = 0x04;
/// `ARM_LPAE_MAIR_ATTR_INC_OWBRWA`.
pub const ARM_LPAE_MAIR_ATTR_INC_OWBRWA: u64 = 0xf4;
/// `ARM_LPAE_MAIR_ATTR_IDX_NC`.
pub const ARM_LPAE_MAIR_ATTR_IDX_NC: u8 = 0;
/// `ARM_LPAE_MAIR_ATTR_IDX_CACHE`.
pub const ARM_LPAE_MAIR_ATTR_IDX_CACHE: u8 = 1;
/// `ARM_LPAE_MAIR_ATTR_IDX_DEV`.
pub const ARM_LPAE_MAIR_ATTR_IDX_DEV: u8 = 2;
/// `ARM_LPAE_MAIR_ATTR_IDX_INC_OCACHE`.
pub const ARM_LPAE_MAIR_ATTR_IDX_INC_OCACHE: u8 = 3;

/// The stage-1 `MAIR` `arm_64_lpae_alloc_pgtable_s1()` programs: NC,
/// write-back, device, inner-NC/outer-WB at indices 0..3.
pub const MAIR: u64 = ARM_LPAE_MAIR_ATTR_NC << (8 * ARM_LPAE_MAIR_ATTR_IDX_NC)
    | ARM_LPAE_MAIR_ATTR_WBRWA << (8 * ARM_LPAE_MAIR_ATTR_IDX_CACHE)
    | ARM_LPAE_MAIR_ATTR_DEVICE << (8 * ARM_LPAE_MAIR_ATTR_IDX_DEV)
    | ARM_LPAE_MAIR_ATTR_INC_OWBRWA << (8 * ARM_LPAE_MAIR_ATTR_IDX_INC_OCACHE);

/// `ARM_LPAE_TCR_PS_*` for an output address size in bits (`TCR.IPS`),
/// or `None` for a size the format cannot express.
#[inline]
#[must_use]
pub const fn ips_for_oas(oas: u8) -> Option<u8> {
    Some(match oas {
        32 => 0,
        36 => 1,
        40 => 2,
        42 => 3,
        44 => 4,
        48 => 5,
        52 => 6,
        _ => return None,
    })
}

/// The translation-control half of a stage-1 context
/// (`struct io_pgtable_cfg.arm_lpae_s1_cfg.tcr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tcr {
    /// `T0SZ` = 64 - input address size.
    pub tsz: u8,
    /// `TG0` (`ARM_LPAE_TCR_TG0_*`).
    pub tg: u8,
    /// `IRGN0`.
    pub irgn: u8,
    /// `ORGN0`.
    pub orgn: u8,
    /// `SH0`.
    pub sh: u8,
    /// `IPS` (`ARM_LPAE_TCR_PS_*`).
    pub ips: u8,
}

impl Tcr {
    /// `arm_64_lpae_alloc_pgtable_s1()` for a 4 KiB granule: walks
    /// inner-shareable write-back when the SMMU is coherent, outer-shareable
    /// non-cacheable when not. `None` for an `oas` without an `IPS` code.
    #[inline]
    #[must_use]
    pub const fn s1_4k(ias: u8, oas: u8, coherent_walk: bool) -> Option<Self> {
        if ias > 64 {
            return None;
        }
        let Some(ips) = ips_for_oas(oas) else {
            return None;
        };
        let (sh, rgn) = if coherent_walk {
            (ARM_LPAE_TCR_SH_IS, ARM_LPAE_TCR_RGN_WBWA)
        } else {
            (ARM_LPAE_TCR_SH_OS, ARM_LPAE_TCR_RGN_NC)
        };
        Some(Self {
            tsz: 64 - ias,
            tg: ARM_LPAE_TCR_TG0_4K,
            irgn: rgn,
            orgn: rgn,
            sh,
            ips,
        })
    }
}
