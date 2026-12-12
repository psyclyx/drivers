//! The ROM / firmware status register (FSR, `hda.h` "FSR" and the ROM
//! status names of `hda-dsp.c`, `mtl.h`): what the ROM and the boot
//! firmware are doing, and the error code beside it.
//!
//! ```text
//!  31     30:28    27:24        23:0
//! HALTED  MODULE  WAIT_STATE   STATE
//! ```

use core::fmt;

use hw::bits::Field;

/// `FSR_STATE_MASK`.
pub const STATE: Field<u32> = Field::new(0, 24);
/// `FSR_WAIT_STATE_MASK`.
pub const WAIT_STATE: Field<u32> = Field::new(24, 4);
/// `FSR_MODULE_MASK`.
pub const MODULE: Field<u32> = Field::new(28, 3);
/// `FSR_HALTED`.
pub const HALTED: u32 = 1 << 31;

/// `FSR_STATE_INIT_DONE`: the ROM is ready for the firmware.
pub const STATE_INIT_DONE: u32 = 0x1;
/// `FSR_STATE_FW_ENTERED`: the firmware (or an IMR image) runs.
pub const STATE_FW_ENTERED: u32 = 0x5;

/// `FSR_MOD_*`: which program writes the register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Module {
    Rom,
    RomBypass,
    BaseFw,
    LpBoot,
    Bringup,
    RomExt,
    Unknown(u8),
}

impl Module {
    const fn decode(v: u32) -> Self {
        match v {
            0 => Self::Rom,
            1 => Self::RomBypass,
            2 => Self::BaseFw,
            3 => Self::LpBoot,
            4 => Self::Bringup,
            5 => Self::RomExt,
            n => Self::Unknown(n as u8),
        }
    }

    /// `fsr_module_names[]`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Rom => "ROM",
            Self::RomBypass => "ROM_BYP",
            Self::BaseFw => "BASE_FW",
            Self::LpBoot => "LP_BOOT",
            Self::Bringup => "BRNGUP",
            Self::RomExt => "ROM_EXT",
            Self::Unknown(_) => "unknown",
        }
    }
}

/// Which ROM's state names apply (`hw_ip_version < SOF_INTEL_ACE_1_0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RomFamily {
    /// `cavs_fsr_rom_state_names`.
    Cavs,
    /// `ace_fsr_rom_state_names`.
    Ace,
}

/// A decoded FSR value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fsr(pub u32);

impl Fsr {
    /// `FSR_TO_STATE_CODE`.
    #[must_use]
    pub const fn state(self) -> u32 {
        self.0 & 0x00ff_ffff
    }
    /// `FSR_TO_WAIT_STATE_CODE`.
    #[must_use]
    pub const fn wait_state(self) -> u8 {
        ((self.0 >> 24) & 0xf) as u8
    }
    /// `FSR_TO_MODULE_CODE`.
    #[must_use]
    pub const fn module(self) -> Module {
        Module::decode((self.0 >> 28) & 0x7)
    }
    /// `FSR_HALTED`: not running.
    #[must_use]
    pub const fn halted(self) -> bool {
        self.0 & HALTED != 0
    }
    /// A ROM status written by an FSR-speaking program (the register reads
    /// all ones when the DSP is gone or the window is off).
    #[must_use]
    pub const fn is_all_ones(self) -> bool {
        self.0 == u32::MAX
    }

    /// `hda_dsp_get_state()`'s state text: bring-up names for `BRNGUP`,
    /// the family's ROM names otherwise; `None` when unknown ("unknown ROM
    /// status value", a generic SOF value).
    #[must_use]
    pub fn state_name(self, family: RomFamily) -> Option<&'static str> {
        let table: &[(u32, &str)] = match (self.module(), family) {
            (Module::Bringup, _) => BRINGUP_STATES,
            (_, RomFamily::Cavs) => CAVS_ROM_STATES,
            (_, RomFamily::Ace) => ACE_ROM_STATES,
        };
        lookup(table, self.state())
    }

    /// `fsr_wait_state_names[]`.
    #[must_use]
    pub fn wait_name(self) -> Option<&'static str> {
        lookup(WAIT_STATES, self.wait_state() as u32)
    }
}

fn lookup(t: &[(u32, &'static str)], code: u32) -> Option<&'static str> {
    t.iter().find(|(c, _)| *c == code).map(|(_, n)| *n)
}

const BRINGUP_STATES: &[(u32, &str)] = &[
    (0x0, "INIT"),
    (0x1, "INIT_DONE"),
    (0x2, "HPSRAM_LOAD"),
    (0x3, "UNPACK_START"),
    (0x4, "IMR_RESTORE"),
    (0x5, "FW_ENTERED"),
];

const WAIT_STATES: &[(u32, &str)] = &[
    (0x1, "IPC_BUSY"),
    (0x2, "IPC_DONE"),
    (0x3, "CACHE_INVALIDATION"),
    (0x4, "LP_SRAM_OFF"),
    (0x5, "DMA_BUFFER_FULL"),
    (0x6, "CSE_CSR"),
];

const CAVS_ROM_STATES: &[(u32, &str)] = &[
    (0x0, "INIT"),
    (0x1, "INIT_DONE"),
    (0x2, "CSE_MANIFEST_LOADED"),
    (0x3, "FW_MANIFEST_LOADED"),
    (0x4, "FW_FW_LOADED"),
    (0x5, "FW_ENTERED"),
    (0x6, "VERIFY_FEATURE_MASK"),
    (0x7, "GET_LOAD_OFFSET"),
    (0x8, "FETCH_ROM_EXT"),
    (0x9, "FETCH_ROM_EXT_DONE"),
    (0x10, "CSE_IMR_REQUEST"),
    (0x11, "CSE_IMR_GRANTED"),
    (0x12, "CSE_VALIDATE_IMAGE_REQUEST"),
    (0x13, "CSE_IMAGE_VALIDATED"),
    (0x20, "CSE_IPC_IFACE_INIT"),
    (0x21, "CSE_IPC_RESET_PHASE_1"),
    (0x22, "CSE_IPC_OPERATIONAL_ENTRY"),
    (0x23, "CSE_IPC_OPERATIONAL"),
    (0x24, "CSE_IPC_DOWN"),
];

const ACE_ROM_STATES: &[(u32, &str)] = &[
    (0x0, "INIT"),
    (0x1, "INIT_DONE"),
    (0x2, "CSE_MANIFEST_LOADED"),
    (0x3, "FW_MANIFEST_LOADED"),
    (0x4, "FW_FW_LOADED"),
    (0x5, "FW_ENTERED"),
    (0x6, "VERIFY_FEATURE_MASK"),
    (0x7, "GET_LOAD_OFFSET"),
    (0x8, "RESET_VECTOR_DONE"),
    (0x9, "PURGE_BOOT"),
    (0xa, "RESTORE_BOOT"),
    (0xb, "FW_ENTRY_POINT"),
    (0xc, "VALIDATE_PUB_KEY"),
    (0xd, "POWER_DOWN_HPSRAM"),
    (0xe, "POWER_DOWN_ULPSRAM"),
    (0xf, "POWER_UP_ULPSRAM_STACK"),
    (0x10, "POWER_UP_HPSRAM_DMA"),
    (0x11, "BEFORE_EP_POINTER_READ"),
    (0x12, "VALIDATE_MANIFEST"),
    (0x13, "VALIDATE_FW_MODULE"),
    (0x14, "PROTECT_IMR_REGION"),
    (0x15, "PUSH_MODEL_ROUTINE"),
    (0x16, "PULL_MODEL_ROUTINE"),
    (0x17, "VALIDATE_PKG_DIR"),
    (0x18, "VALIDATE_CPD"),
    (0x19, "VALIDATE_CSS_MAN_HEADER"),
    (0x1a, "VALIDATE_BLOB_SVN"),
    (0x1b, "VERIFY_IFWI_PARTITION"),
    (0x1c, "REMOVE_ACCESS_CONTROL"),
    (0x1d, "AUTH_BYPASS"),
    (0x1e, "AUTH_ENABLED"),
    (0x1f, "INIT_DMA"),
    (0x20, "PURGE_FW_ENTRY"),
    (0x21, "PURGE_FW_END"),
    (0x22, "CLEAN_UP_BSS_DONE"),
    (0x23, "IMR_RESTORE_ENTRY"),
    (0x24, "IMR_RESTORE_END"),
    (0x25, "FW_MANIFEST_IN_DMA_BUFF"),
    (0x26, "LOAD_CSE_MAN_TO_IMR"),
    (0x27, "LOAD_FW_MAN_TO_IMR"),
    (0x28, "LOAD_FW_CODE_TO_IMR"),
    (0x29, "FW_LOADING_DONE"),
    (0x2a, "FW_CODE_LOADED"),
    (0x2b, "VERIFY_IMAGE_TYPE"),
    (0x2c, "AUTH_API_INIT"),
    (0x2d, "AUTH_API_PROC"),
    (0x2e, "AUTH_API_FIRST_BUSY"),
    (0x2f, "AUTH_API_FIRST_RESULT"),
    (0x30, "AUTH_API_CLEANUP"),
];

/// `HDA_DSP_ROM_*`: the error code register beside the FSR.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RomError(pub u32);

const ROM_ERRORS: &[(u32, &str)] = &[
    (40, "cse error"),
    (41, "cse wrong response"),
    (42, "IMR too small"),
    (43, "base fw not found"),
    (44, "signature verification failed"),
    (45, "ipc fatal error"),
    (46, "L2 cache error"),
    (47, "load offset too small"),
    (50, "API ptr invalid"),
    (51, "base fw incompatible"),
    (0xBEE0_0000, "unhandled interrupt"),
    (0xECC0_0000, "ECC memory hole"),
    (0xCAFE_0000, "kernel exception"),
    (0xBEEF_0000, "user exception"),
    (0xDECA_F000, "unexpected reset"),
    (0x4c4c_4e55, "null FW entry point"),
];

impl RomError {
    /// `hda_dsp_rom_fw_error_texts[]`.
    #[must_use]
    pub fn text(self) -> Option<&'static str> {
        lookup(ROM_ERRORS, self.0)
    }
}

impl fmt::Display for RomError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:#x} ({})", self.0, self.text().unwrap_or("unknown"))
    }
}

/// `hda_dsp_get_state()`'s line, for a given ROM family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RomState {
    /// The status register.
    pub fsr: Fsr,
    /// The error/status code register (`rom_status_reg + 4`).
    pub error: RomError,
    /// Which ROM names apply.
    pub family: RomFamily,
}

impl fmt::Display for RomState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Some(state) = self.fsr.state_name(self.family) else {
            return write!(f, "{:#010x}: unknown ROM status value", self.fsr.0);
        };
        write!(
            f,
            "{:#010x}: module: {}, state: {state}",
            self.fsr.0,
            self.fsr.module().name()
        )?;
        if self.fsr.wait_state() != 0 {
            write!(
                f,
                ", waiting for: {}",
                self.fsr.wait_name().unwrap_or("unknown")
            )?;
        }
        f.write_str(if self.fsr.halted() {
            ", not running"
        } else {
            ", running"
        })?;
        if self.error.0 != 0 {
            let what = if self.fsr.state() == STATE_FW_ENTERED {
                "status code"
            } else {
                "error code"
            };
            write!(f, "; {what}: {}", self.error)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::format;

    #[test]
    fn linux_lines() {
        let s = RomState {
            fsr: Fsr(0x0000_0001),
            error: RomError(0),
            family: RomFamily::Cavs,
        };
        assert_eq!(
            format!("{s}"),
            "0x00000001: module: ROM, state: INIT_DONE, running"
        );
        let s = RomState {
            fsr: Fsr(HALTED | (2 << 24) | 0x13),
            error: RomError(44),
            family: RomFamily::Cavs,
        };
        assert_eq!(
            format!("{s}"),
            "0x82000013: module: ROM, state: CSE_IMAGE_VALIDATED, waiting for: IPC_DONE, not running; error code: 0x2c (signature verification failed)"
        );
        let s = RomState {
            fsr: Fsr((2 << 28) | 0x5),
            error: RomError(0xCAFE_0000),
            family: RomFamily::Ace,
        };
        assert!(format!("{s}").ends_with("status code: 0xcafe0000 (kernel exception)"));
        assert_eq!(
            Fsr((4 << 28) | 3).state_name(RomFamily::Ace),
            Some("UNPACK_START")
        );
        assert_eq!(Fsr(0x2a).state_name(RomFamily::Cavs), None);
        assert_eq!(Fsr(0x2a).state_name(RomFamily::Ace), Some("FW_CODE_LOADED"));
    }

    proptest! {
        #[test]
        fn fields_partition_the_word(v in any::<u32>()) {
            let f = Fsr(v);
            let rebuilt = f.state()
                | ((f.wait_state() as u32) << 24)
                | (match f.module() {
                    Module::Rom => 0, Module::RomBypass => 1, Module::BaseFw => 2,
                    Module::LpBoot => 3, Module::Bringup => 4, Module::RomExt => 5,
                    Module::Unknown(n) => n as u32,
                } << 28)
                | if f.halted() { HALTED } else { 0 };
            prop_assert_eq!(rebuilt, v);
            let _ = format!("{}", RomState { fsr: f, error: RomError(v), family: RomFamily::Ace });
        }
    }
}
