//! The firmware's error logs in device memory (`fw/dump.c`
//! `struct iwl_error_event_table`, `struct iwl_umac_error_event_table`;
//! `fw/img.c` `iwl_fw_lookup_assert_desc()`).
//!
//! When the firmware asserts it writes a table of words at the addresses
//! its alive notification (or the file's debug-address TLVs) named. The
//! transport reads them through the device-memory window; these decoders
//! turn the words into the values Linux prints.

use core::fmt;

/// Words of `struct iwl_error_event_table` (`LOG_ERROR_TABLE_API_S_VER_3`).
pub const LMAC_TABLE_WORDS: usize = 38;
/// Words of `struct iwl_umac_error_event_table`.
pub const UMAC_TABLE_WORDS: usize = 15;
/// `FW_SYSASSERT_CPU_MASK`.
pub const FW_SYSASSERT_CPU_MASK: u32 = 0xf000_0000;
/// `FW_SYSASSERT_PNVM_MISSING`.
pub const FW_SYSASSERT_PNVM_MISSING: u32 = 0x0010_070d;
/// `ERROR_START_OFFSET`.
pub const ERROR_START_OFFSET: u32 = 4;
/// `ERROR_ELEM_SIZE`.
pub const ERROR_ELEM_SIZE: u32 = 7 * 4;

/// `iwl_trans_is_hw_error_value()`: a read of a dead or powered-down
/// device returns `0xa5a5a5aX` or `0x5a5a5a5X`.
#[must_use]
pub const fn is_hw_error_value(v: u32) -> bool {
    (v & !0xf) == 0xa5a5_a5a0 || (v & !0xf) == 0x5a5a_5a50
}

/// `advanced_lookup[]` (`fw/img.c`), without the `ADVANCED_SYSASSERT`
/// catch-all.
pub const ASSERT_DESCS: &[(&str, u32)] = &[
    ("NMI_INTERRUPT_WDG", 0x34),
    ("SYSASSERT", 0x35),
    ("UCODE_VERSION_MISMATCH", 0x37),
    ("BAD_COMMAND", 0x38),
    ("BAD_COMMAND", 0x39),
    ("NMI_INTERRUPT_DATA_ACTION_PT", 0x3C),
    ("FATAL_ERROR", 0x3D),
    ("NMI_TRM_HW_ERR", 0x46),
    ("NMI_INTERRUPT_TRM", 0x4C),
    ("NMI_INTERRUPT_BREAK_POINT", 0x54),
    ("NMI_INTERRUPT_WDG_RXF_FULL", 0x5C),
    ("NMI_INTERRUPT_WDG_NO_RBD_RXF_FULL", 0x64),
    ("NMI_INTERRUPT_HOST", 0x66),
    ("NMI_INTERRUPT_LMAC_FATAL", 0x70),
    ("NMI_INTERRUPT_UMAC_FATAL", 0x71),
    ("NMI_INTERRUPT_OTHER_LMAC_FATAL", 0x73),
    ("NMI_INTERRUPT_ACTION_PT", 0x7C),
    ("NMI_INTERRUPT_UNKNOWN", 0x84),
    ("NMI_INTERRUPT_INST_ACTION_PT", 0x86),
    ("NMI_INTERRUPT_PREG", 0x88),
    ("PNVM_MISSING", FW_SYSASSERT_PNVM_MISSING),
];

/// `iwl_fw_lookup_assert_desc()`: the name of an error id (the CPU bits
/// ignored), `"ADVANCED_SYSASSERT"` when none matches.
#[must_use]
pub fn assert_desc(id: u32) -> &'static str {
    let id = id & !FW_SYSASSERT_CPU_MASK;
    ASSERT_DESCS
        .iter()
        .find(|(_, n)| *n == id)
        .map_or("ADVANCED_SYSASSERT", |(name, _)| name)
}

/// `struct iwl_error_event_table`: the members Linux prints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LmacError {
    /// `valid`: entries in the log (0: empty).
    pub valid: u32,
    /// `error_id`.
    pub error_id: u32,
    /// `trm_hw_status0`, `trm_hw_status1`.
    pub trm_hw_status: [u32; 2],
    /// `blink2`.
    pub blink2: u32,
    /// `ilink1`, `ilink2`.
    pub ilink: [u32; 2],
    /// `data1`..`data3`.
    pub data: [u32; 3],
    /// `bcon_time`, `tsf_low`, `tsf_hi`.
    pub time: [u32; 3],
    /// `gp1`, `gp2`.
    pub gp: [u32; 2],
    /// `fw_rev_type`.
    pub fw_rev_type: u32,
    /// `major`, `minor`.
    pub version: (u32, u32),
    /// `hw_ver`, `brd_ver`.
    pub hw: (u32, u32),
    /// `log_pc`.
    pub log_pc: u32,
    /// `frame_ptr`, `stack_ptr`.
    pub frame_stack: (u32, u32),
    /// `hcmd`: the last host command header.
    pub hcmd: u32,
    /// `isr0`..`isr4`.
    pub isr: [u32; 5],
    /// `last_cmd_id`.
    pub last_cmd_id: u32,
    /// `wait_event`.
    pub wait_event: u32,
    /// `l2p_control`, `l2p_duration`, `l2p_mhvalid`, `l2p_addr_match`.
    pub l2p: [u32; 4],
    /// `lmpm_pmg_sel`.
    pub lmpm_pmg_sel: u32,
    /// `u_timestamp`.
    pub u_timestamp: u32,
    /// `flow_handler`.
    pub flow_handler: u32,
}

impl LmacError {
    /// Decode the words read from the table's address.
    #[must_use]
    pub const fn decode(w: &[u32; LMAC_TABLE_WORDS]) -> Self {
        Self {
            valid: w[0],
            error_id: w[1],
            trm_hw_status: [w[2], w[3]],
            blink2: w[4],
            ilink: [w[5], w[6]],
            data: [w[7], w[8], w[9]],
            time: [w[10], w[11], w[12]],
            gp: [w[13], w[14]],
            fw_rev_type: w[15],
            version: (w[16], w[17]),
            hw: (w[18], w[19]),
            log_pc: w[20],
            frame_stack: (w[21], w[22]),
            hcmd: w[23],
            isr: [w[24], w[25], w[26], w[27], w[28]],
            last_cmd_id: w[29],
            wait_event: w[30],
            l2p: [w[31], w[32], w[33], w[34]],
            lmpm_pmg_sel: w[35],
            u_timestamp: w[36],
            flow_handler: w[37],
        }
    }
    /// Encode (for models).
    #[must_use]
    pub const fn encode(&self) -> [u32; LMAC_TABLE_WORDS] {
        [
            self.valid,
            self.error_id,
            self.trm_hw_status[0],
            self.trm_hw_status[1],
            self.blink2,
            self.ilink[0],
            self.ilink[1],
            self.data[0],
            self.data[1],
            self.data[2],
            self.time[0],
            self.time[1],
            self.time[2],
            self.gp[0],
            self.gp[1],
            self.fw_rev_type,
            self.version.0,
            self.version.1,
            self.hw.0,
            self.hw.1,
            self.log_pc,
            self.frame_stack.0,
            self.frame_stack.1,
            self.hcmd,
            self.isr[0],
            self.isr[1],
            self.isr[2],
            self.isr[3],
            self.isr[4],
            self.last_cmd_id,
            self.wait_event,
            self.l2p[0],
            self.l2p[1],
            self.l2p[2],
            self.l2p[3],
            self.lmpm_pmg_sel,
            self.u_timestamp,
            self.flow_handler,
        ]
    }
    /// Does the log hold an entry (`ERROR_START_OFFSET <= valid *
    /// ERROR_ELEM_SIZE`, Linux's "Start IWL Error Log Dump")?
    #[must_use]
    pub const fn has_entries(&self) -> bool {
        (self.valid as u64) * (ERROR_ELEM_SIZE as u64) >= ERROR_START_OFFSET as u64
    }
}

/// `struct iwl_umac_error_event_table`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UmacError {
    /// `valid`.
    pub valid: u32,
    /// `error_id`.
    pub error_id: u32,
    /// `blink1`, `blink2`.
    pub blink: [u32; 2],
    /// `ilink1`, `ilink2`.
    pub ilink: [u32; 2],
    /// `data1`..`data3`.
    pub data: [u32; 3],
    /// `umac_major`, `umac_minor`.
    pub version: (u32, u32),
    /// `frame_pointer`, `stack_pointer`.
    pub frame_stack: (u32, u32),
    /// `cmd_header`: the last host command the UMAC handled.
    pub cmd_header: u32,
    /// `nic_isr_pref`.
    pub nic_isr_pref: u32,
}

impl UmacError {
    /// Decode the words read from the table's address.
    #[must_use]
    pub const fn decode(w: &[u32; UMAC_TABLE_WORDS]) -> Self {
        Self {
            valid: w[0],
            error_id: w[1],
            blink: [w[2], w[3]],
            ilink: [w[4], w[5]],
            data: [w[6], w[7], w[8]],
            version: (w[9], w[10]),
            frame_stack: (w[11], w[12]),
            cmd_header: w[13],
            nic_isr_pref: w[14],
        }
    }
    /// Encode (for models).
    #[must_use]
    pub const fn encode(&self) -> [u32; UMAC_TABLE_WORDS] {
        [
            self.valid,
            self.error_id,
            self.blink[0],
            self.blink[1],
            self.ilink[0],
            self.ilink[1],
            self.data[0],
            self.data[1],
            self.data[2],
            self.version.0,
            self.version.1,
            self.frame_stack.0,
            self.frame_stack.1,
            self.cmd_header,
            self.nic_isr_pref,
        ]
    }
}

/// What the error logs amount to: the class of the assert, for the
/// recovery decision and the log line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AssertKind {
    /// No table had an entry.
    None,
    /// The firmware reported that the platform NVM is missing
    /// (`FW_SYSASSERT_PNVM_MISSING`): the caller must load a PNVM, a reset
    /// alone will not help.
    PnvmMissing,
    /// `NMI_INTERRUPT_HOST`: the host asked for it (an NMI the driver forced).
    HostNmi,
    /// Any other NMI (`NMI_INTERRUPT_*`): a watchdog or hardware fault.
    Nmi,
    /// `SYSASSERT`, `FATAL_ERROR`, `BAD_COMMAND`, ..: a firmware assert.
    Assert,
}

impl AssertKind {
    /// Classify an error id.
    #[must_use]
    pub fn of(id: u32) -> Self {
        let bare = id & !FW_SYSASSERT_CPU_MASK;
        if bare == FW_SYSASSERT_PNVM_MISSING {
            AssertKind::PnvmMissing
        } else if bare == 0x66 {
            AssertKind::HostNmi
        } else if assert_desc(id).starts_with("NMI_") {
            AssertKind::Nmi
        } else {
            AssertKind::Assert
        }
    }
}

/// The decoded error logs of one firmware failure
/// (`iwl_fwrt_dump_error_logs()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ErrorDump {
    /// LMAC 1 and 2 (`None`: no table address, or the read failed).
    pub lmac: [Option<LmacError>; 2],
    /// UMAC.
    pub umac: Option<UmacError>,
    /// `UMAG_SB_CPU_2_STATUS` / `UMAG_SB_CPU_1_STATUS`: the ROM/IML state
    /// and data1 (22000+; 8000/9000 have `SB_CPU_*`).
    pub iml: Option<(u32, u32)>,
}

impl ErrorDump {
    /// The first error id Linux would print: LMAC 1's, else UMAC's.
    #[must_use]
    pub fn error_id(&self) -> Option<u32> {
        self.lmac[0]
            .filter(LmacError::has_entries)
            .map(|t| t.error_id)
            .or_else(|| self.umac.filter(|u| u.valid != 0).map(|u| u.error_id))
    }
    /// The class of the failure.
    #[must_use]
    pub fn kind(&self) -> AssertKind {
        // The UMAC's PNVM-missing assert matters more than whatever the
        // LMAC logged after it.
        if let Some(u) = self.umac.filter(|u| u.valid != 0)
            && AssertKind::of(u.error_id) == AssertKind::PnvmMissing
        {
            return AssertKind::PnvmMissing;
        }
        self.error_id().map_or(AssertKind::None, AssertKind::of)
    }
}

impl fmt::Display for ErrorDump {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.error_id() {
            Some(id) => write!(f, "{id:#010x} | {}", assert_desc(id)),
            None => f.write_str("no error log"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn descs_are_linuxs() {
        assert_eq!(assert_desc(0x34), "NMI_INTERRUPT_WDG");
        assert_eq!(assert_desc(0x2000_0071), "NMI_INTERRUPT_UMAC_FATAL");
        assert_eq!(assert_desc(0x1234), "ADVANCED_SYSASSERT");
        assert_eq!(AssertKind::of(0x35), AssertKind::Assert);
        assert_eq!(AssertKind::of(0x66), AssertKind::HostNmi);
        assert_eq!(AssertKind::of(0x84), AssertKind::Nmi);
        assert_eq!(AssertKind::of(0x1010_070d), AssertKind::PnvmMissing);
        assert!(is_hw_error_value(0xa5a5_a5a2));
        assert!(is_hw_error_value(0x5a5a_5a5f));
        assert!(!is_hw_error_value(0xa5a5_a5b0));
    }

    proptest! {
        #[test]
        fn lmac_round_trips(w in any::<[u32; 32]>(), x in any::<[u32; 6]>()) {
            let mut words = [0u32; LMAC_TABLE_WORDS];
            words[..32].copy_from_slice(&w);
            words[32..].copy_from_slice(&x);
            prop_assert_eq!(LmacError::decode(&words).encode(), words);
        }

        #[test]
        fn umac_round_trips(w in any::<[u32; 15]>()) {
            prop_assert_eq!(UmacError::decode(&w).encode(), w);
        }

        /// The kind follows the id Linux prints first.
        #[test]
        fn kind_follows_first_log(lv in 0u32..3, le in any::<u32>(), uv in 0u32..3, ue in any::<u32>()) {
            let d = ErrorDump {
                lmac: [Some(LmacError { valid: lv, error_id: le, ..LmacError::default() }), None],
                umac: Some(UmacError { valid: uv, error_id: ue, ..UmacError::default() }),
                iml: None,
            };
            let want = if lv > 0 { Some(le) } else if uv > 0 { Some(ue) } else { None };
            prop_assert_eq!(d.error_id(), want);
            if uv > 0 && AssertKind::of(ue) == AssertKind::PnvmMissing {
                prop_assert_eq!(d.kind(), AssertKind::PnvmMissing);
            } else {
                prop_assert_eq!(d.kind(), want.map_or(AssertKind::None, AssertKind::of));
            }
        }
    }
}
