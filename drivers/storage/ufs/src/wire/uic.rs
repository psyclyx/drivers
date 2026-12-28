//! UIC (UniPro Interconnect Layer) commands: the four dwords written to
//! `UICCMDARG1..3` and `UICCMD` (UFSHCI §5.6, Linux `struct uic_command`,
//! `ufshcd_dispatch_uic_cmd()`), and the UniPro/M-PHY attribute ids Linux
//! uses (`include/ufs/unipro.h`).

/// UIC command opcodes (`enum uic_cmd_dme`).
pub mod opcode {
    /// `UIC_CMD_DME_GET`.
    pub const DME_GET: u8 = 0x01;
    /// `UIC_CMD_DME_SET`.
    pub const DME_SET: u8 = 0x02;
    /// `UIC_CMD_DME_PEER_GET`.
    pub const DME_PEER_GET: u8 = 0x03;
    /// `UIC_CMD_DME_PEER_SET`.
    pub const DME_PEER_SET: u8 = 0x04;
    /// `UIC_CMD_DME_POWERON`.
    pub const DME_POWERON: u8 = 0x10;
    /// `UIC_CMD_DME_POWEROFF`.
    pub const DME_POWEROFF: u8 = 0x11;
    /// `UIC_CMD_DME_ENABLE`.
    pub const DME_ENABLE: u8 = 0x12;
    /// `UIC_CMD_DME_RESET`.
    pub const DME_RESET: u8 = 0x14;
    /// `UIC_CMD_DME_END_PT_RST`.
    pub const DME_END_PT_RST: u8 = 0x15;
    /// `UIC_CMD_DME_LINK_STARTUP`.
    pub const DME_LINK_STARTUP: u8 = 0x16;
    /// `UIC_CMD_DME_HIBER_ENTER`.
    pub const DME_HIBER_ENTER: u8 = 0x17;
    /// `UIC_CMD_DME_HIBER_EXIT`.
    pub const DME_HIBER_EXIT: u8 = 0x18;
    /// `UIC_CMD_DME_TEST_MODE`.
    pub const DME_TEST_MODE: u8 = 0x1A;
}

/// UIC configuration result / generic error codes (`ARG2[7:0]` on
/// completion).
pub mod result {
    /// `UIC_CMD_RESULT_SUCCESS`.
    pub const SUCCESS: u8 = 0x00;
    /// `UIC_CMD_RESULT_INVALID_ATTR` (also `UIC_CMD_RESULT_FAILURE`).
    pub const INVALID_ATTR: u8 = 0x01;
    /// `UIC_CMD_RESULT_INVALID_ATTR_VALUE`.
    pub const INVALID_ATTR_VALUE: u8 = 0x02;
    /// `UIC_CMD_RESULT_READ_ONLY_ATTR`.
    pub const READ_ONLY_ATTR: u8 = 0x03;
    /// `UIC_CMD_RESULT_WRITE_ONLY_ATTR`.
    pub const WRITE_ONLY_ATTR: u8 = 0x04;
    /// `UIC_CMD_RESULT_BAD_INDEX`.
    pub const BAD_INDEX: u8 = 0x05;
    /// `UIC_CMD_RESULT_LOCKED_ATTR`.
    pub const LOCKED_ATTR: u8 = 0x06;
    /// `UIC_CMD_RESULT_BAD_TEST_FEATURE_INDEX`.
    pub const BAD_TEST_FEATURE_INDEX: u8 = 0x07;
    /// `UIC_CMD_RESULT_PEER_COMM_FAILURE`.
    pub const PEER_COMM_FAILURE: u8 = 0x08;
    /// `UIC_CMD_RESULT_BUSY`.
    pub const BUSY: u8 = 0x09;
    /// `UIC_CMD_RESULT_DME_FAILURE`.
    pub const DME_FAILURE: u8 = 0x0A;
}

/// `MASK_UIC_COMMAND_RESULT`.
pub const MASK_UIC_COMMAND_RESULT: u32 = 0xFF;
/// `COMMAND_OPCODE_MASK`.
pub const COMMAND_OPCODE_MASK: u32 = 0xFF;

/// UniPro / M-PHY attribute ids (`include/ufs/unipro.h`), the subset this
/// driver and its model use.
pub mod attr {
    /// `PA_AVAILTXDATALANES`.
    pub const PA_AVAILTXDATALANES: u16 = 0x1520;
    /// `PA_AVAILRXDATALANES`.
    pub const PA_AVAILRXDATALANES: u16 = 0x1540;
    /// `PA_LOCAL_TX_LCC_ENABLE`.
    pub const PA_LOCAL_TX_LCC_ENABLE: u16 = 0x155E;
    /// `PA_ACTIVETXDATALANES`.
    pub const PA_ACTIVETXDATALANES: u16 = 0x1560;
    /// `PA_CONNECTEDTXDATALANES`.
    pub const PA_CONNECTEDTXDATALANES: u16 = 0x1561;
    /// `PA_TXGEAR`.
    pub const PA_TXGEAR: u16 = 0x1568;
    /// `PA_TXTERMINATION`.
    pub const PA_TXTERMINATION: u16 = 0x1569;
    /// `PA_HSSERIES`.
    pub const PA_HSSERIES: u16 = 0x156A;
    /// `PA_PWRMODE`.
    pub const PA_PWRMODE: u16 = 0x1571;
    /// `PA_ACTIVERXDATALANES`.
    pub const PA_ACTIVERXDATALANES: u16 = 0x1580;
    /// `PA_CONNECTEDRXDATALANES`.
    pub const PA_CONNECTEDRXDATALANES: u16 = 0x1581;
    /// `PA_RXGEAR`.
    pub const PA_RXGEAR: u16 = 0x1583;
    /// `PA_RXTERMINATION`.
    pub const PA_RXTERMINATION: u16 = 0x1584;
    /// `PA_MAXRXPWMGEAR`.
    pub const PA_MAXRXPWMGEAR: u16 = 0x1586;
    /// `PA_MAXRXHSGEAR`.
    pub const PA_MAXRXHSGEAR: u16 = 0x1587;
    /// `PA_RXHSUNTERMCAP`.
    pub const PA_RXHSUNTERMCAP: u16 = 0x15A5;
    /// `PA_HIBERN8TIME`.
    pub const PA_HIBERN8TIME: u16 = 0x15A7;
    /// `PA_TACTIVATE`.
    pub const PA_TACTIVATE: u16 = 0x15A8;
    /// `PA_GRANULARITY`.
    pub const PA_GRANULARITY: u16 = 0x15AA;
    /// `PA_PWRMODEUSERDATA0`.
    pub const PA_PWRMODEUSERDATA0: u16 = 0x15B0;
    /// UniPro high-speed adaptation type.
    pub const PA_TXHSADAPTTYPE: u16 = 0x15d4;
    /// No adaptation (gears below HS-G4).
    pub const PA_NO_ADAPT: u32 = 3;
    /// Initial adaptation (HS-G4 and faster).
    pub const PA_INITIAL_ADAPT: u32 = 1;
    /// `PA_TX_HSG1_SYNC_LENGTH`.
    pub const PA_TX_HSG1_SYNC_LENGTH: u16 = 0x1552;
    /// `DME_LOCALFC0PROTECTIONTIMEOUTVAL`.
    pub const DME_LOCALFC0PROTECTIONTIMEOUTVAL: u16 = 0xD041;
    /// `DME_LOCALTC0REPLAYTIMEOUTVAL`.
    pub const DME_LOCALTC0REPLAYTIMEOUTVAL: u16 = 0xD042;
    /// `DME_LOCALAFC0REQTIMEOUTVAL`.
    pub const DME_LOCALAFC0REQTIMEOUTVAL: u16 = 0xD043;
    /// `TX_LCC_ENABLE` (M-PHY, selected per TX lane).
    pub const TX_LCC_ENABLE: u16 = 0x002C;
    /// `PA_MAXDATALANES`.
    pub const PA_MAXDATALANES: u16 = 4;
    /// `DL_FC0ProtectionTimeOutVal_Default` (also FC1).
    pub const DL_FC0_PROTECTION_TIMEOUT_DEFAULT: u32 = 8191;
    /// `DL_TC0ReplayTimeOutVal_Default` (also TC1).
    pub const DL_TC0_REPLAY_TIMEOUT_DEFAULT: u32 = 65535;
    /// `DL_AFC0ReqTimeOutVal_Default` (also AFC1).
    pub const DL_AFC0_REQ_TIMEOUT_DEFAULT: u32 = 32767;
    /// `PA_HS_MODE_A`.
    pub const PA_HS_MODE_A: u32 = 1;
    /// `PA_HS_MODE_B`.
    pub const PA_HS_MODE_B: u32 = 2;
    /// `UFS_MAX_LANES`.
    pub const UFS_MAX_LANES: u32 = 2;
    /// `UFS_PWM_G1`.
    pub const UFS_PWM_G1: u32 = 1;
    /// `UFS_HS_G4`.
    pub const UFS_HS_G4: u32 = 4;
}

/// A link power configuration (`struct ufs_pa_layer_attr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PaLayerAttr {
    /// RX gear.
    pub gear_rx: u32,
    /// TX gear.
    pub gear_tx: u32,
    /// Active RX lanes.
    pub lane_rx: u32,
    /// Active TX lanes.
    pub lane_tx: u32,
    /// RX power mode ([`pwr_mode`]).
    pub pwr_rx: u8,
    /// TX power mode.
    pub pwr_tx: u8,
    /// HS series (`PA_HS_MODE_A`/`B`), 0 in PWM.
    pub hs_rate: u32,
}

impl PaLayerAttr {
    /// What the link is in right after link startup
    /// (`ufshcd_init_pwr_info()`): PWM-G1, one lane, SLOW-AUTO.
    pub const AFTER_LINK_STARTUP: Self = Self {
        gear_rx: attr::UFS_PWM_G1,
        gear_tx: attr::UFS_PWM_G1,
        lane_rx: 1,
        lane_tx: 1,
        pwr_rx: pwr_mode::SLOWAUTO_MODE,
        pwr_tx: pwr_mode::SLOWAUTO_MODE,
        hs_rate: 0,
    };

    /// Is either direction a fast (HS) mode?
    #[inline]
    #[must_use]
    pub const fn any_fast(&self) -> bool {
        is_fast(self.pwr_rx) || is_fast(self.pwr_tx)
    }

    /// The `PA_PWRMODE` value (`pwr_rx << 4 | pwr_tx`).
    #[inline]
    #[must_use]
    pub const fn pwr_mode(&self) -> u32 {
        pwr_mode::encode(self.pwr_rx, self.pwr_tx)
    }

    /// The DME_SET sequence `ufshcd_dme_change_power_mode()` issues before
    /// `PA_PWRMODE`, in order, as `(attribute, value)`. With
    /// `skip_unipro_timeouts` (`UFSHCD_QUIRK_SKIP_DEF_UNIPRO_TIMEOUT_SETTING`)
    /// the nine timeout writes are left out. Returns the array and how many
    /// entries are used.
    #[must_use]
    pub const fn dme_sets(&self, skip_unipro_timeouts: bool) -> ([(u16, u32); 16], usize) {
        let mut out = [(0u16, 0u32); 16];
        let mut n = 0;
        out[n] = (attr::PA_RXGEAR, self.gear_rx);
        n += 1;
        out[n] = (attr::PA_ACTIVERXDATALANES, self.lane_rx);
        n += 1;
        out[n] = (attr::PA_RXTERMINATION, is_fast(self.pwr_rx) as u32);
        n += 1;
        out[n] = (attr::PA_TXGEAR, self.gear_tx);
        n += 1;
        out[n] = (attr::PA_ACTIVETXDATALANES, self.lane_tx);
        n += 1;
        out[n] = (attr::PA_TXTERMINATION, is_fast(self.pwr_tx) as u32);
        n += 1;
        if self.any_fast() {
            out[n] = (attr::PA_HSSERIES, self.hs_rate);
            n += 1;
        }
        if !skip_unipro_timeouts {
            let t = [
                (
                    attr::PA_PWRMODEUSERDATA0,
                    attr::DL_FC0_PROTECTION_TIMEOUT_DEFAULT,
                ),
                (
                    attr::PA_PWRMODEUSERDATA0 + 1,
                    attr::DL_TC0_REPLAY_TIMEOUT_DEFAULT,
                ),
                (
                    attr::PA_PWRMODEUSERDATA0 + 2,
                    attr::DL_AFC0_REQ_TIMEOUT_DEFAULT,
                ),
                (
                    attr::PA_PWRMODEUSERDATA0 + 3,
                    attr::DL_FC0_PROTECTION_TIMEOUT_DEFAULT,
                ),
                (
                    attr::PA_PWRMODEUSERDATA0 + 4,
                    attr::DL_TC0_REPLAY_TIMEOUT_DEFAULT,
                ),
                (
                    attr::PA_PWRMODEUSERDATA0 + 5,
                    attr::DL_AFC0_REQ_TIMEOUT_DEFAULT,
                ),
                (
                    attr::DME_LOCALFC0PROTECTIONTIMEOUTVAL,
                    attr::DL_FC0_PROTECTION_TIMEOUT_DEFAULT,
                ),
                (
                    attr::DME_LOCALTC0REPLAYTIMEOUTVAL,
                    attr::DL_TC0_REPLAY_TIMEOUT_DEFAULT,
                ),
                (
                    attr::DME_LOCALAFC0REQTIMEOUTVAL,
                    attr::DL_AFC0_REQ_TIMEOUT_DEFAULT,
                ),
            ];
            let mut i = 0;
            while i < t.len() {
                out[n] = t[i];
                n += 1;
                i += 1;
            }
        }
        (out, n)
    }
}

/// Is `m` a fast (HS) mode (`FAST_MODE` or `FASTAUTO_MODE`)?
#[inline]
#[must_use]
pub const fn is_fast(m: u8) -> bool {
    m == pwr_mode::FAST_MODE || m == pwr_mode::FASTAUTO_MODE
}

/// Power modes for `PA_PWRMODE` (`enum ufs_pa_pwr_mode`).
pub mod pwr_mode {
    /// `FAST_MODE`.
    pub const FAST_MODE: u8 = 1;
    /// `SLOW_MODE`.
    pub const SLOW_MODE: u8 = 2;
    /// `FASTAUTO_MODE`.
    pub const FASTAUTO_MODE: u8 = 4;
    /// `SLOWAUTO_MODE`.
    pub const SLOWAUTO_MODE: u8 = 5;
    /// `UNCHANGED`.
    pub const UNCHANGED: u8 = 7;
    /// `PWRMODE_MASK`.
    pub const PWRMODE_MASK: u8 = 0xF;
    /// `PWRMODE_RX_OFFSET`.
    pub const PWRMODE_RX_OFFSET: u32 = 4;

    /// The `PA_PWRMODE` value for `rx` and `tx` modes
    /// (`ufshcd_change_power_mode()`: `pwr_rx << 4 | pwr_tx`).
    #[inline]
    #[must_use]
    pub const fn encode(rx: u8, tx: u8) -> u32 {
        (((rx & PWRMODE_MASK) as u32) << PWRMODE_RX_OFFSET) | (tx & PWRMODE_MASK) as u32
    }
    /// `(rx, tx)` from a `PA_PWRMODE` value.
    #[inline]
    #[must_use]
    pub const fn decode(v: u32) -> (u8, u8) {
        (
            ((v >> PWRMODE_RX_OFFSET) as u8) & PWRMODE_MASK,
            (v as u8) & PWRMODE_MASK,
        )
    }
    /// Is this a slow (PWM) mode? (`ufshcd_get_op_mode()` == `LS_MODE`).
    #[inline]
    #[must_use]
    pub const fn is_slow(m: u8) -> bool {
        m == SLOW_MODE || m == SLOWAUTO_MODE
    }
}

/// `UIC_ARG_MIB_SEL(attr, sel)`: argument 1 of a DME get/set.
#[inline]
#[must_use]
pub const fn mib_sel(attr: u16, sel: u16) -> u32 {
    ((attr as u32) << 16) | sel as u32
}

/// `UIC_ARG_MIB(attr)`.
#[inline]
#[must_use]
pub const fn mib(attr: u16) -> u32 {
    mib_sel(attr, 0)
}

/// `UIC_GET_ATTR_ID(v)`.
#[inline]
#[must_use]
pub const fn attr_id(arg1: u32) -> u16 {
    (arg1 >> 16) as u16
}

/// `UIC_ARG_ATTR_TYPE(t)`: argument 2 of a DME set (attribute set type:
/// 0 normal, 1 static).
#[inline]
#[must_use]
pub const fn attr_type(t: u8) -> u32 {
    (t as u32) << 16
}

/// One UIC command as written to the four registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct UicCommand {
    /// `UICCMD` opcode (one of [`opcode`]).
    pub opcode: u8,
    /// `UICCMDARG1`.
    pub arg1: u32,
    /// `UICCMDARG2` (the result code field, bits 7:0, is written as 0).
    pub arg2: u32,
    /// `UICCMDARG3`.
    pub arg3: u32,
}

impl UicCommand {
    /// A command with no arguments (link startup, hibernate, reset,
    /// enable).
    #[inline]
    #[must_use]
    pub const fn bare(opcode: u8) -> Self {
        Self {
            opcode,
            arg1: 0,
            arg2: 0,
            arg3: 0,
        }
    }
    /// `DME_LINK_STARTUP` (`ufshcd_dme_link_startup()`).
    pub const LINK_STARTUP: Self = Self::bare(opcode::DME_LINK_STARTUP);
    /// `DME_RESET` (`ufshcd_dme_reset()`).
    pub const RESET: Self = Self::bare(opcode::DME_RESET);
    /// `DME_ENABLE` (`ufshcd_dme_enable()`).
    pub const ENABLE: Self = Self::bare(opcode::DME_ENABLE);
    /// `DME_HIBER_ENTER` (`ufshcd_uic_hibern8_enter()`).
    pub const HIBER_ENTER: Self = Self::bare(opcode::DME_HIBER_ENTER);
    /// `DME_HIBER_EXIT` (`ufshcd_uic_hibern8_exit()`).
    pub const HIBER_EXIT: Self = Self::bare(opcode::DME_HIBER_EXIT);
    /// `DME_END_PT_RST`.
    pub const END_PT_RST: Self = Self::bare(opcode::DME_END_PT_RST);

    /// `DME_GET` / `DME_PEER_GET` of `attr_sel` (`ufshcd_dme_get_attr()`).
    #[inline]
    #[must_use]
    pub const fn dme_get(attr_sel: u32, peer: bool) -> Self {
        Self {
            opcode: if peer {
                opcode::DME_PEER_GET
            } else {
                opcode::DME_GET
            },
            arg1: attr_sel,
            arg2: 0,
            arg3: 0,
        }
    }

    /// `DME_SET` / `DME_PEER_SET` of `attr_sel` to `value` with set type
    /// `attr_set` (`ufshcd_dme_set_attr()`).
    #[inline]
    #[must_use]
    pub const fn dme_set(attr_sel: u32, attr_set: u8, value: u32, peer: bool) -> Self {
        Self {
            opcode: if peer {
                opcode::DME_PEER_SET
            } else {
                opcode::DME_SET
            },
            arg1: attr_sel,
            arg2: attr_type(attr_set),
            arg3: value,
        }
    }

    /// Is this a power-mode-changing command whose completion is the
    /// `UPMS`/`UHES`/`UHXS` interrupt rather than `UCCS` alone
    /// (`ufshcd_uic_pwr_ctrl()` users: hibernate enter/exit and
    /// `DME_SET(PA_PWRMODE)`)?
    #[inline]
    #[must_use]
    pub const fn is_power_control(&self) -> bool {
        match self.opcode {
            opcode::DME_HIBER_ENTER | opcode::DME_HIBER_EXIT => true,
            opcode::DME_SET => attr_id(self.arg1) == attr::PA_PWRMODE,
            _ => false,
        }
    }

    /// The `UICCMD` register value (`uic_cmd->command & COMMAND_OPCODE_MASK`).
    #[inline]
    #[must_use]
    pub const fn command_reg(&self) -> u32 {
        self.opcode as u32 & COMMAND_OPCODE_MASK
    }
}

/// Argument 2's result field after completion (`argument2 &
/// MASK_UIC_COMMAND_RESULT`).
#[inline]
#[must_use]
pub const fn result_code(arg2: u32) -> u8 {
    (arg2 & MASK_UIC_COMMAND_RESULT) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_encodings() {
        assert_eq!(mib(attr::PA_PWRMODE), 0x1571_0000);
        assert_eq!(mib_sel(attr::PA_RXHSUNTERMCAP, 3), 0x15A5_0003);
        let c = UicCommand::dme_set(mib(attr::PA_PWRMODE), 0, pwr_mode::encode(1, 1), false);
        assert!(c.is_power_control());
        assert_eq!(c.arg3, 0x11);
        assert!(!UicCommand::dme_get(mib(attr::PA_PWRMODE), false).is_power_control());
        assert!(UicCommand::HIBER_ENTER.is_power_control());
        assert!(!UicCommand::LINK_STARTUP.is_power_control());
        assert_eq!(UicCommand::LINK_STARTUP.command_reg(), 0x16);
        assert_eq!(UicCommand::dme_get(0, true).opcode, opcode::DME_PEER_GET);
    }

    proptest! {
        #[test]
        fn mib_roundtrip(a: u16, s: u16) {
            let v = mib_sel(a, s);
            prop_assert_eq!(attr_id(v), a);
            prop_assert_eq!(v as u16, s);
        }

        #[test]
        fn dme_sets_shape(rx in 0u8..8, tx in 0u8..8, skip: bool, g: u32) {
            let a = PaLayerAttr { gear_rx: g, gear_tx: g, lane_rx: 1, lane_tx: 1, pwr_rx: rx, pwr_tx: tx, hs_rate: 2 };
            let (v, n) = a.dme_sets(skip);
            let want = 6 + usize::from(is_fast(rx) || is_fast(tx)) + if skip { 0 } else { 9 };
            prop_assert_eq!(n, want);
            prop_assert_eq!(v[0], (attr::PA_RXGEAR, g));
            prop_assert_eq!(v[2].1, u32::from(is_fast(rx)));
        }

        #[test]
        fn pwr_mode_roundtrip(rx in 0u8..16, tx in 0u8..16) {
            prop_assert_eq!(pwr_mode::decode(pwr_mode::encode(rx, tx)), (rx, tx));
        }
    }
}
