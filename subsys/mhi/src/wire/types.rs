//! The small enumerations of the MHI specification as total newtypes: a
//! value the device reports that Linux does not name is still a value
//! (`include/linux/mhi.h` `enum mhi_state`, `enum mhi_ee_type`;
//! `common.h` `enum mhi_pkt_type`, `enum mhi_ev_ccs`, `enum mhi_ch_state`,
//! `enum mhi_cmd_type`).

use core::fmt;

macro_rules! named {
    ($(#[$m:meta])* $Name:ident($T:ty) { $($(#[$vm:meta])* $C:ident = $v:expr, $s:literal;)* }) => {
        $(#[$m])*
        #[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
        pub struct $Name(pub $T);

        impl $Name {
            $( $(#[$vm])* pub const $C: Self = Self($v); )*

            /// Linux's name for the value, if it has one.
            #[must_use]
            pub const fn name(self) -> Option<&'static str> {
                match self.0 {
                    $( $v => Some($s), )*
                    _ => None,
                }
            }
        }

        impl fmt::Debug for $Name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                match self.name() {
                    Some(n) => f.write_str(n),
                    None => write!(f, "{}({:#x})", stringify!($Name), self.0),
                }
            }
        }

        impl fmt::Display for $Name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                fmt::Debug::fmt(self, f)
            }
        }
    };
}

named! {
    /// `enum mhi_state`: the MHI state in `MHICTRL`/`MHISTATUS` and in
    /// state-change events.
    MhiState(u8) {
        /// `MHI_STATE_RESET`.
        RESET = 0x0, "RESET";
        /// `MHI_STATE_READY`.
        READY = 0x1, "READY";
        /// `MHI_STATE_M0`: active.
        M0 = 0x2, "M0";
        /// `MHI_STATE_M1`: the device asks to go idle.
        M1 = 0x3, "M1";
        /// `MHI_STATE_M2`: low power, host may ring doorbells.
        M2 = 0x4, "M2";
        /// `MHI_STATE_M3`: suspended.
        M3 = 0x5, "M3";
        /// `MHI_STATE_M3_FAST`.
        M3_FAST = 0x6, "M3_FAST";
        /// `MHI_STATE_BHI`.
        BHI = 0x7, "BHI";
        /// `MHI_STATE_SYS_ERR`.
        SYS_ERR = 0xff, "SYS ERROR";
    }
}

impl MhiState {
    /// `mhi_is_active()`: M0 through M3_FAST.
    #[must_use]
    pub const fn is_active(self) -> bool {
        self.0 >= Self::M0.0 && self.0 <= Self::M3_FAST.0
    }
}

named! {
    /// `enum mhi_ee_type`: the execution environment in `BHI_EXECENV` and
    /// in EE events.
    Ee(u32) {
        /// `MHI_EE_PBL`: primary boot loader.
        PBL = 0, "PRIMARY BOOTLOADER";
        /// `MHI_EE_SBL`: secondary boot loader.
        SBL = 1, "SECONDARY BOOTLOADER";
        /// `MHI_EE_AMSS`: mission mode.
        AMSS = 2, "MISSION MODE";
        /// `MHI_EE_RDDM`: RAM dump download mode.
        RDDM = 3, "RAMDUMP DOWNLOAD MODE";
        /// `MHI_EE_WFW`: WLAN firmware.
        WFW = 4, "WLAN FIRMWARE";
        /// `MHI_EE_PTHRU`: pass through.
        PTHRU = 5, "PASS THROUGH";
        /// `MHI_EE_EDL`: emergency download.
        EDL = 6, "EMERGENCY DOWNLOAD";
        /// `MHI_EE_FP`: flash programmer.
        FP = 7, "FLASH PROGRAMMER";
        /// `MHI_EE_DISABLE_TRANSITION` (host-local).
        DISABLE_TRANSITION = 8, "DISABLE";
        /// `MHI_EE_NOT_SUPPORTED` (host-local).
        NOT_SUPPORTED = 9, "NOT SUPPORTED";
        /// `MHI_EE_MAX` (host-local: "unknown").
        MAX = 10, "INVALID_EE";
    }
}

impl Ee {
    /// `MHI_IN_PBL()`.
    #[must_use]
    pub const fn in_pbl(self) -> bool {
        matches!(self, Self::PBL | Self::PTHRU | Self::EDL)
    }
    /// `MHI_POWER_UP_CAPABLE()`.
    #[must_use]
    pub const fn power_up_capable(self) -> bool {
        self.in_pbl() || matches!(self, Self::AMSS)
    }
    /// `MHI_FW_LOAD_CAPABLE()`.
    #[must_use]
    pub const fn fw_load_capable(self) -> bool {
        matches!(self, Self::PBL | Self::EDL)
    }
    /// `MHI_IN_MISSION_MODE()`.
    #[must_use]
    pub const fn in_mission_mode(self) -> bool {
        matches!(self, Self::AMSS | Self::WFW | Self::FP)
    }
    /// The `enum mhi_ch_ee_mask` bit of this EE (`BIT(ee)`), 0 past 31.
    #[must_use]
    pub const fn mask(self) -> u32 {
        if self.0 < 32 { 1 << self.0 } else { 0 }
    }
}

named! {
    /// `enum mhi_pkt_type`: bits 23..16 of a ring element's second dword.
    PktType(u8) {
        /// `MHI_PKT_TYPE_INVALID`.
        INVALID = 0x0, "INVALID";
        /// `MHI_PKT_TYPE_NOOP_CMD`.
        NOOP_CMD = 0x1, "NOOP_CMD";
        /// `MHI_PKT_TYPE_TRANSFER`.
        TRANSFER = 0x2, "TRANSFER";
        /// `MHI_PKT_TYPE_COALESCING`.
        COALESCING = 0x8, "COALESCING";
        /// `MHI_PKT_TYPE_RESET_CHAN_CMD`.
        RESET_CHAN_CMD = 0x10, "RESET_CHAN_CMD";
        /// `MHI_PKT_TYPE_STOP_CHAN_CMD`.
        STOP_CHAN_CMD = 0x11, "STOP_CHAN_CMD";
        /// `MHI_PKT_TYPE_START_CHAN_CMD`.
        START_CHAN_CMD = 0x12, "START_CHAN_CMD";
        /// `MHI_PKT_TYPE_STATE_CHANGE_EVENT`.
        STATE_CHANGE_EVENT = 0x20, "STATE_CHANGE_EVENT";
        /// `MHI_PKT_TYPE_CMD_COMPLETION_EVENT`.
        CMD_COMPLETION_EVENT = 0x21, "CMD_COMPLETION_EVENT";
        /// `MHI_PKT_TYPE_TX_EVENT`.
        TX_EVENT = 0x22, "TX_EVENT";
        /// `MHI_PKT_TYPE_RSC_TX_EVENT`.
        RSC_TX_EVENT = 0x28, "RSC_TX_EVENT";
        /// `MHI_PKT_TYPE_EE_EVENT`.
        EE_EVENT = 0x40, "EE_EVENT";
        /// `MHI_PKT_TYPE_TSYNC_EVENT`.
        TSYNC_EVENT = 0x48, "TSYNC_EVENT";
        /// `MHI_PKT_TYPE_BW_REQ_EVENT`.
        BW_REQ_EVENT = 0x50, "BW_REQ_EVENT";
    }
}

named! {
    /// `enum mhi_ev_ccs`: an event's completion code.
    EvCode(u8) {
        /// `MHI_EV_CC_INVALID`.
        INVALID = 0x0, "INVALID";
        /// `MHI_EV_CC_SUCCESS`.
        SUCCESS = 0x1, "SUCCESS";
        /// `MHI_EV_CC_EOT`: end of transfer.
        EOT = 0x2, "EOT";
        /// `MHI_EV_CC_OVERFLOW`.
        OVERFLOW = 0x3, "OVERFLOW";
        /// `MHI_EV_CC_EOB`: end of block.
        EOB = 0x4, "EOB";
        /// `MHI_EV_CC_OOB`: out of buffers (doorbell mode).
        OOB = 0x5, "OOB";
        /// `MHI_EV_CC_DB_MODE`.
        DB_MODE = 0x6, "DB_MODE";
        /// `MHI_EV_CC_UNDEFINED_ERR`.
        UNDEFINED_ERR = 0x10, "UNDEFINED_ERR";
        /// `MHI_EV_CC_BAD_TRE`.
        BAD_TRE = 0x11, "BAD_TRE";
    }
}

named! {
    /// `enum mhi_ch_state`: the `CHSTATE` field of a channel context.
    ChState(u8) {
        /// `MHI_CH_STATE_DISABLED`.
        DISABLED = 0, "DISABLED";
        /// `MHI_CH_STATE_ENABLED`.
        ENABLED = 1, "ENABLED";
        /// `MHI_CH_STATE_RUNNING`.
        RUNNING = 2, "RUNNING";
        /// `MHI_CH_STATE_SUSPENDED`.
        SUSPENDED = 3, "SUSPENDED";
        /// `MHI_CH_STATE_STOP`.
        STOP = 4, "STOP";
        /// `MHI_CH_STATE_ERROR`.
        ERROR = 5, "ERROR";
    }
}

named! {
    /// `enum mhi_cmd_type`.
    CmdType(u8) {
        /// `MHI_CMD_NOP`.
        NOP = 1, "NOP";
        /// `MHI_CMD_RESET_CHAN`.
        RESET_CHAN = 16, "RESET_CHAN";
        /// `MHI_CMD_STOP_CHAN`.
        STOP_CHAN = 17, "STOP_CHAN";
        /// `MHI_CMD_START_CHAN`.
        START_CHAN = 18, "START_CHAN";
    }
}

/// `enum mhi_ch_type` values a channel context's `chtype` carries.
pub mod chtype {
    /// `MHI_CH_TYPE_OUTBOUND` (`DMA_TO_DEVICE`).
    pub const OUTBOUND: u32 = 1;
    /// `MHI_CH_TYPE_INBOUND` (`DMA_FROM_DEVICE`).
    pub const INBOUND: u32 = 2;
    /// `MHI_CH_TYPE_INBOUND_COALESCED`.
    pub const INBOUND_COALESCED: u32 = 3;
}

/// `enum mhi_er_type`.
pub mod ertype {
    /// `MHI_ER_TYPE_INVALID`.
    pub const INVALID: u32 = 0;
    /// `MHI_ER_TYPE_VALID`.
    pub const VALID: u32 = 1;
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;

    #[test]
    fn predicates_match_internal_h() {
        for v in 0..12 {
            let ee = Ee(v);
            assert_eq!(ee.in_pbl(), matches!(v, 0 | 5 | 6), "{ee}");
            assert_eq!(ee.power_up_capable(), matches!(v, 0 | 2 | 5 | 6));
            assert_eq!(ee.fw_load_capable(), matches!(v, 0 | 6));
            assert_eq!(ee.in_mission_mode(), matches!(v, 2 | 4 | 7));
        }
        assert_eq!(Ee::AMSS.mask(), 0x4);
        assert_eq!(Ee(40).mask(), 0);
        assert!(MhiState::M0.is_active() && !MhiState::SYS_ERR.is_active());
        assert_eq!(format!("{}", MhiState::SYS_ERR), "SYS ERROR");
        assert_eq!(format!("{:?}", EvCode(0x42)), "EvCode(0x42)");
    }
}
