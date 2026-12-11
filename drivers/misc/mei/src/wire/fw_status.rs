//! The host firmware status registers (`PCI_CFG_HFS_1..6` in
//! configuration space): what `mei_me_fw_status()` reads and
//! `mei_fw_status2str()` prints, and the fields the probe quirks test.
//!
//! Linux names only the bits it acts on (`hw-me-regs.h`). The rest of
//! `HFS_1`'s layout is Intel's `HFSTS1` as coreboot's `union me_hfsts1`
//! (`src/soc/intel/common/block/include/intelblocks/cse.h`) spells it; it
//! agrees with Linux where both name a bit (`D0I3` at 31, `OPMODE` at
//! 16..20).

use core::fmt;

use hw::bitfield;

bitfield! {
    /// `HFS_1` (`HFSTS1`).
    pub struct Hfs1(u32) {
        /// `working_state`: [`WorkingState`].
        WORKING_STATE: [0..4],
        /// `mfg_mode`: manufacturing mode.
        MFG_MODE: [4],
        /// `fpt_bad`: the flash partition table is bad.
        FPT_BAD: [5],
        /// `operation_state`.
        OPERATION_STATE: [6..9],
        /// `fw_init_complete`.
        FW_INIT_COMPLETE: [9],
        /// `ft_bup_ld_flr`: bring-up loader failure.
        FT_BUP_LD_FLR: [10],
        /// `update_in_progress`.
        UPDATE_IN_PROGRESS: [11],
        /// `error_code`: 0 is no error.
        ERROR_CODE: [12..16],
        /// `operation_mode` (`PCI_CFG_HFS_1_OPMODE_MSK`): 0xf is SPS <= 4.0.
        OPERATION_MODE: [16..20],
        /// `reset_count`.
        RESET_COUNT: [20..24],
        /// `boot_options_present`.
        BOOT_OPTIONS_PRESENT: [24],
        /// `invoke_enhance_dbg_mode`.
        ENHANCED_DEBUG: [25],
        /// `bist_test_state`.
        BIST_TEST_STATE: [26],
        /// `bist_reset_request`.
        BIST_RESET_REQUEST: [27],
        /// `current_power_source`.
        CURRENT_POWER_SOURCE: [28..30],
        /// `d3_support_valid`.
        D3_SUPPORT_VALID: [30],
        /// `d0i3_support_valid` (`PCI_CFG_HFS_1_D0I3_MSK`).
        D0I3_SUPPORT_VALID: [31],
    }
}

/// `HFS_1.working_state` (coreboot `ME_HFS1_CWS_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WorkingState {
    /// 0: in reset.
    Reset,
    /// 1: initialising.
    Init,
    /// 2: recovery.
    Recovery,
    /// 5: normal.
    Normal,
    /// 6: disable wait.
    DisableWait,
    /// 7: transition.
    Transition,
    /// 8: invalid CPU plugged in.
    Invalid,
    /// Any other value.
    Other(u8),
}

impl Hfs1 {
    /// The working state.
    #[must_use]
    pub const fn working_state(self) -> WorkingState {
        match self.get(Self::WORKING_STATE) {
            0 => WorkingState::Reset,
            1 => WorkingState::Init,
            2 => WorkingState::Recovery,
            5 => WorkingState::Normal,
            6 => WorkingState::DisableWait,
            7 => WorkingState::Transition,
            8 => WorkingState::Invalid,
            v => WorkingState::Other(v as u8),
        }
    }
    /// `PCI_CFG_HFS_1_D0I3_MSK`: does the firmware support D0i3?
    #[must_use]
    pub const fn d0i3_supported(self) -> bool {
        self.is_set(Self::D0I3_SUPPORT_VALID)
    }
    /// `mei_me_fw_type_sps_4()`: operation mode SPS (<= 4.0).
    #[must_use]
    pub const fn is_sps_4(self) -> bool {
        self.get(Self::OPERATION_MODE) == 0xf
    }
}

bitfield! {
    /// `HFS_2`: the bits Linux reads.
    pub struct Hfs2(u32) {
        /// `PCI_CFG_HFS_2_D3_BLOCK`: firmware blocks power gating.
        D3_BLOCK: [7],
        /// Node Manager firmware (`mei_me_fw_type_nm()`: bit 9 set...).
        NM: [9],
        /// ...and bit 10 (DM) clear.
        DM: [10],
        /// `PCI_CFG_HFS_2_PM_EVENT_MASK`.
        PM_EVENT: [24..28],
    }
}

impl Hfs2 {
    /// `mei_me_fw_type_nm()`: Node Manager firmware (NM set, DM clear).
    #[must_use]
    pub const fn is_nm(self) -> bool {
        self.is_set(Self::NM) && !self.is_set(Self::DM)
    }
}

bitfield! {
    /// `HFS_3`: the SKU fields Linux reads.
    pub struct Hfs3(u32) {
        /// `PCI_CFG_HFS_3_EXT_SKU_MSK`.
        EXT_SKU: [0..4],
        /// `PCI_CFG_HFS_3_FW_SKU_MSK` (bits 4..7).
        FW_SKU: [4..7],
    }
}

impl Hfs3 {
    /// `mei_me_fw_type_sps_ign()`: an SPS or ignition firmware SKU.
    #[must_use]
    pub const fn is_sps_or_ign(self) -> bool {
        let sku = self.0 & crate::regs::cfg::PCI_CFG_HFS_3_FW_SKU_MSK;
        sku == crate::regs::cfg::PCI_CFG_HFS_3_FW_SKU_IGN
            || sku == crate::regs::cfg::PCI_CFG_HFS_3_FW_SKU_SPS
    }
    /// `mei_cfg_kind_ioe()`: an IOE extended SKU.
    #[must_use]
    pub const fn is_ioe(self) -> bool {
        self.get(Self::EXT_SKU) == crate::regs::cfg::PCI_CFG_HFS_3_EXT_SKU_IOE
    }
}

/// `MEI_FW_STATUS_MAX`.
pub const MEI_FW_STATUS_MAX: usize = 6;

/// `struct mei_fw_status`: the board's firmware status registers, read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwStatus {
    /// How many of [`status`](Self::status) are valid.
    pub count: usize,
    /// The values, in the board's register order.
    pub status: [u32; MEI_FW_STATUS_MAX],
}

impl FwStatus {
    /// The valid values.
    #[must_use]
    pub fn values(&self) -> &[u32] {
        &self.status[..self.count.min(MEI_FW_STATUS_MAX)]
    }
    /// `HFS_1`, if the board has it.
    #[must_use]
    pub fn hfs1(&self) -> Option<Hfs1> {
        self.values().first().map(|&v| Hfs1(v))
    }
}

impl fmt::Display for FwStatus {
    /// `mei_fw_status2str()`: `"%08X "` per register, the last space dropped.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, v) in self.values().iter().enumerate() {
            if i > 0 {
                f.write_str(" ")?;
            }
            write!(f, "{v:08X}")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::cfg;
    use std::string::ToString;

    #[test]
    fn matches_linux_masks() {
        assert!(Hfs1(cfg::PCI_CFG_HFS_1_D0I3_MSK).d0i3_supported());
        assert!(Hfs1(cfg::PCI_CFG_HFS_1_OPMODE_SPS).is_sps_4());
        assert!(!Hfs1(0x0001_0000).is_sps_4());
        assert!(Hfs2(cfg::PCI_CFG_HFS_2_D3_BLOCK).is_set(Hfs2::D3_BLOCK));
        assert!(Hfs2(0x200).is_nm());
        assert!(!Hfs2(0x600).is_nm());
        assert!(Hfs3(0x60).is_sps_or_ign());
        assert!(Hfs3(0x00).is_sps_or_ign());
        assert!(!Hfs3(0x50).is_sps_or_ign());
        assert!(Hfs3(0x51).is_ioe());
        assert_eq!(Hfs1(0x9000_0245).working_state(), WorkingState::Normal);
        assert!(Hfs1(0x9000_0245).is_set(Hfs1::FW_INIT_COMPLETE));
    }

    #[test]
    fn prints_like_mei_fw_status2str() {
        let s = FwStatus {
            count: 2,
            status: [0x9000_0245, 0x8611_0126, 0, 0, 0, 0],
        };
        assert_eq!(s.to_string(), "90000245 86110126");
        assert_eq!(FwStatus::default().to_string(), "");
    }
}
