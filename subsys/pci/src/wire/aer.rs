//! Advanced Error Reporting decode (`pcie/aer.c`): the error bit names
//! Linux prints, the agent and layer classification (`AER_GET_AGENT`,
//! `AER_GET_LAYER_ERROR`), the root error status (`aer_isr_one_error()`),
//! advisory non-fatal computation (`aer_compute_anfe_status()`), header-log
//! presence (`tlp_header_logged()`), and a structured report that
//! displays as `aer_print_error()` does.

use crate::regs::{
    ErrCap, PCI_ERR_CAP_COMP_TIME_LOG, PCI_ERR_COR_ADV_NFAT, PCI_ERR_COR_BAD_DLLP,
    PCI_ERR_COR_BAD_TLP, PCI_ERR_COR_INTERNAL, PCI_ERR_COR_LOG_OVER, PCI_ERR_COR_RCVR,
    PCI_ERR_COR_REP_ROLL, PCI_ERR_COR_REP_TIMER, PCI_ERR_ROOT_COR_RCV, PCI_ERR_ROOT_FATAL_RCV,
    PCI_ERR_ROOT_MULTI_COR_RCV, PCI_ERR_ROOT_MULTI_UNCOR_RCV, PCI_ERR_ROOT_UNCOR_RCV,
    PCI_ERR_UNC_ACSV, PCI_ERR_UNC_ATOMEG, PCI_ERR_UNC_COMP_ABORT, PCI_ERR_UNC_COMP_TIME,
    PCI_ERR_UNC_DMWR_BLK, PCI_ERR_UNC_ECRC, PCI_ERR_UNC_IDE_CHECK, PCI_ERR_UNC_INTN,
    PCI_ERR_UNC_MALF_TLP, PCI_ERR_UNC_MCBTLP, PCI_ERR_UNC_MISR_IDE, PCI_ERR_UNC_PCRC_CHECK,
    PCI_ERR_UNC_POISON_BLK, PCI_ERR_UNC_POISON_TLP, PCI_ERR_UNC_SURPDN, PCI_ERR_UNC_TLPPRE,
    PCI_ERR_UNC_UNSUP, PCI_ERR_UNC_UNX_COMP, PCI_ERR_UNC_XLAT_BLK, PCI_EXP_DEVSTA_NFED,
};

/// `AER_CORRECTABLE` / `AER_NONFATAL` / `AER_FATAL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Severity {
    /// `ERR_COR`.
    Correctable,
    /// `ERR_NONFATAL`.
    NonFatal,
    /// `ERR_FATAL`.
    Fatal,
}

impl Severity {
    /// `aer_error_severity_string[]`.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Severity::Correctable => "Corrected",
            Severity::NonFatal => "Uncorrectable (Non-Fatal)",
            Severity::Fatal => "Uncorrectable (Fatal)",
        }
    }
}

/// `aer_correctable_error_string[]`, indexed by bit.
pub const CORRECTABLE_NAMES: [Option<&str>; 32] = {
    let mut t: [Option<&str>; 32] = [None; 32];
    t[0] = Some("RxErr");
    t[6] = Some("BadTLP");
    t[7] = Some("BadDLLP");
    t[8] = Some("Rollover");
    t[12] = Some("Timeout");
    t[13] = Some("NonFatalErr");
    t[14] = Some("CorrIntErr");
    t[15] = Some("HeaderOF");
    t
};

/// `aer_uncorrectable_error_string[]`, indexed by bit.
pub const UNCORRECTABLE_NAMES: [Option<&str>; 32] = {
    let mut t: [Option<&str>; 32] = [None; 32];
    t[0] = Some("Undefined");
    t[4] = Some("DLP");
    t[5] = Some("SDES");
    t[12] = Some("TLP");
    t[13] = Some("FCP");
    t[14] = Some("CmpltTO");
    t[15] = Some("CmpltAbrt");
    t[16] = Some("UnxCmplt");
    t[17] = Some("RxOF");
    t[18] = Some("MalfTLP");
    t[19] = Some("ECRC");
    t[20] = Some("UnsupReq");
    t[21] = Some("ACSViol");
    t[22] = Some("UncorrIntErr");
    t[23] = Some("BlockedTLP");
    t[24] = Some("AtomicOpBlocked");
    t[25] = Some("TLPBlockedErr");
    t[26] = Some("PoisonTLPBlocked");
    t[27] = Some("DMWrReqBlocked");
    t[28] = Some("IDECheck");
    t[29] = Some("MisIDETLP");
    t[30] = Some("PCRC_CHECK");
    t[31] = Some("TLPXlatBlocked");
    t
};

/// `aer_agent_string[]` (`AER_AGENT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Agent {
    /// `AER_AGENT_RECEIVER`.
    Receiver,
    /// `AER_AGENT_REQUESTER`.
    Requester,
    /// `AER_AGENT_COMPLETER`.
    Completer,
    /// `AER_AGENT_TRANSMITTER`.
    Transmitter,
    /// `AER_AGENT_COMPONENT`.
    Component,
    /// `AER_AGENT_UNDEF`.
    Undefined,
}

impl Agent {
    /// The string Linux prints.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Agent::Receiver => "Receiver",
            Agent::Requester => "Requester",
            Agent::Completer => "Completer",
            Agent::Transmitter => "Transmitter",
            Agent::Component => "Component",
            Agent::Undefined => "",
        }
    }
}

/// `aer_error_layer[]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Layer {
    /// `AER_PHYSICAL_LAYER_ERROR`.
    Physical,
    /// `AER_DATA_LINK_LAYER_ERROR`.
    DataLink,
    /// `AER_TRANSACTION_LAYER_ERROR`.
    Transaction,
    /// `AER_GENERAL_ERROR`.
    General,
    /// `AER_UNDEF_ERROR`.
    Undefined,
}

impl Layer {
    /// The string Linux prints.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Layer::Physical => "Physical Layer",
            Layer::DataLink => "Data Link Layer",
            Layer::Transaction => "Transaction Layer",
            Layer::General => "General",
            Layer::Undefined => "",
        }
    }
}

/// `AER_GET_AGENT(severity, bit)`.
#[must_use]
pub const fn agent(severity: Severity, bit: u32) -> Agent {
    let cor = matches!(severity, Severity::Correctable);
    let completer = if cor { 0 } else { PCI_ERR_UNC_COMP_ABORT };
    let requester = if cor { 0 } else { PCI_ERR_UNC_COMP_TIME };
    let transmitter = if cor {
        PCI_ERR_COR_REP_ROLL | PCI_ERR_COR_REP_TIMER
    } else {
        PCI_ERR_UNC_POISON_BLK
            | PCI_ERR_UNC_ATOMEG
            | PCI_ERR_UNC_DMWR_BLK
            | PCI_ERR_UNC_XLAT_BLK
            | PCI_ERR_UNC_TLPPRE
    };
    let component = if cor {
        PCI_ERR_COR_INTERNAL | PCI_ERR_COR_LOG_OVER
    } else {
        PCI_ERR_UNC_INTN | PCI_ERR_UNC_SURPDN
    };
    let undef = if cor { PCI_ERR_COR_ADV_NFAT } else { 0 };
    if bit & completer != 0 {
        Agent::Completer
    } else if bit & requester != 0 {
        Agent::Requester
    } else if bit & transmitter != 0 {
        Agent::Transmitter
    } else if bit & component != 0 {
        Agent::Component
    } else if bit & undef != 0 {
        Agent::Undefined
    } else {
        Agent::Receiver
    }
}

/// `AER_GET_LAYER_ERROR(severity, bit)`.
#[must_use]
pub const fn layer(severity: Severity, bit: u32) -> Layer {
    let cor = matches!(severity, Severity::Correctable);
    let physical = if cor { PCI_ERR_COR_RCVR } else { 0 };
    let data_link = if cor {
        PCI_ERR_COR_BAD_TLP | PCI_ERR_COR_BAD_DLLP | PCI_ERR_COR_REP_ROLL | PCI_ERR_COR_REP_TIMER
    } else {
        PCI_ERR_UNC_DLP | PCI_ERR_UNC_SURPDN
    };
    let general = if cor {
        PCI_ERR_COR_INTERNAL | PCI_ERR_COR_LOG_OVER
    } else {
        PCI_ERR_UNC_INTN
    };
    let undef = if cor { PCI_ERR_COR_ADV_NFAT } else { 0 };
    if bit & physical != 0 {
        Layer::Physical
    } else if bit & data_link != 0 {
        Layer::DataLink
    } else if bit & general != 0 {
        Layer::General
    } else if bit & undef != 0 {
        Layer::Undefined
    } else {
        Layer::Transaction
    }
}

use crate::regs::PCI_ERR_UNC_DLP;

/// `ERR_COR_ID(d)`: the correctable error source id in
/// `PCI_ERR_ROOT_ERR_SRC`.
#[inline]
#[must_use]
pub const fn err_cor_id(src: u32) -> u16 {
    (src & 0xffff) as u16
}
/// `ERR_UNCOR_ID(d)`: the uncorrectable error source id.
#[inline]
#[must_use]
pub const fn err_uncor_id(src: u32) -> u16 {
    (src >> 16) as u16
}

/// One of the up to two errors a root port's status describes
/// (`aer_isr_one_error()` reports the correctable one first).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RootError {
    /// `AER_CORRECTABLE`, or fatal/non-fatal per `PCI_ERR_ROOT_FATAL_RCV`.
    pub severity: Severity,
    /// The requester id from `PCI_ERR_ROOT_ERR_SRC` (bus:dev.fn as the
    /// 16-bit routing id).
    pub source_id: u16,
    /// `PCI_ERR_ROOT_MULTI_*_RCV`.
    pub multi: bool,
}

/// Decode `PCI_ERR_ROOT_STATUS` and `PCI_ERR_ROOT_ERR_SRC` into the errors
/// received, correctable first (`aer_isr_one_error()`).
#[must_use]
pub const fn root_errors(status: u32, src: u32) -> [Option<RootError>; 2] {
    let mut out = [None, None];
    let mut n = 0;
    if status & PCI_ERR_ROOT_COR_RCV != 0 {
        out[n] = Some(RootError {
            severity: Severity::Correctable,
            source_id: err_cor_id(src),
            multi: status & PCI_ERR_ROOT_MULTI_COR_RCV != 0,
        });
        n += 1;
    }
    if status & PCI_ERR_ROOT_UNCOR_RCV != 0 {
        out[n] = Some(RootError {
            severity: if status & PCI_ERR_ROOT_FATAL_RCV != 0 {
                Severity::Fatal
            } else {
                Severity::NonFatal
            },
            source_id: err_uncor_id(src),
            multi: status & PCI_ERR_ROOT_MULTI_UNCOR_RCV != 0,
        });
    }
    out
}

/// `AER_ANFE`: uncorrectable errors that are always advisory non-fatal.
pub const AER_ANFE: u32 = PCI_ERR_UNC_UNX_COMP | PCI_ERR_UNC_ATOMEG | PCI_ERR_UNC_DMWR_BLK;
/// `AER_POSSIBLE_ANFE`: ones the agent may signal as advisory.
pub const AER_POSSIBLE_ANFE: u32 = PCI_ERR_UNC_POISON_TLP
    | PCI_ERR_UNC_POISON_BLK
    | PCI_ERR_UNC_ECRC
    | PCI_ERR_UNC_UNSUP
    | PCI_ERR_UNC_COMP_TIME
    | PCI_ERR_UNC_COMP_ABORT
    | PCI_ERR_UNC_ACSV
    | PCI_ERR_UNC_TLPPRE
    | PCI_ERR_UNC_PCRC_CHECK;
/// `AER_LOG_TLP_MASKS`: errors for which a header is always logged.
pub const AER_LOG_TLP_MASKS: u32 = PCI_ERR_UNC_POISON_TLP
    | PCI_ERR_UNC_POISON_BLK
    | PCI_ERR_UNC_ECRC
    | PCI_ERR_UNC_UNSUP
    | PCI_ERR_UNC_COMP_ABORT
    | PCI_ERR_UNC_UNX_COMP
    | PCI_ERR_UNC_ACSV
    | PCI_ERR_UNC_MCBTLP
    | PCI_ERR_UNC_ATOMEG
    | PCI_ERR_UNC_DMWR_BLK
    | PCI_ERR_UNC_XLAT_BLK
    | PCI_ERR_UNC_TLPPRE
    | PCI_ERR_UNC_MALF_TLP
    | PCI_ERR_UNC_IDE_CHECK
    | PCI_ERR_UNC_MISR_IDE
    | PCI_ERR_UNC_PCRC_CHECK;

/// `aer_compute_anfe_status()`: which unmasked, non-fatal uncorrectable
/// errors count as Advisory Non-Fatal given `PCI_EXP_DEVSTA`.
#[must_use]
pub const fn compute_anfe_status(
    devsta: u16,
    uncor_status: u32,
    uncor_mask: u32,
    uncor_severity: u32,
) -> u32 {
    let uncor = uncor_status & !uncor_mask & !uncor_severity;
    let mut anfe = uncor & AER_ANFE;
    if devsta & PCI_EXP_DEVSTA_NFED == 0 {
        anfe |= uncor & AER_POSSIBLE_ANFE;
    }
    anfe
}

/// `tlp_header_logged()`: does the header log hold a TLP for `status`
/// given the capabilities/control word?
#[must_use]
pub const fn tlp_header_logged(status: u32, capctl: u32) -> bool {
    if status & AER_LOG_TLP_MASKS != 0 {
        return true;
    }
    status & PCI_ERR_UNC_COMP_TIME != 0 && capctl & PCI_ERR_CAP_COMP_TIME_LOG != 0
}

/// The TLP header log (`struct pcie_tlp_log` without prefixes beyond the
/// four dwords the standard log holds).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TlpLog {
    /// `PCI_ERR_HEADER_LOG`: four dwords.
    pub dw: [u32; 4],
    /// `PCI_ERR_PREFIX_LOG`: up to four prefix dwords, when
    /// `PCI_ERR_CAP_PREFIX_LOG_PRESENT`.
    pub prefix: [u32; 4],
    /// How many of `prefix` are valid.
    pub prefix_len: u8,
}

/// One device's error, as `aer_get_device_error_info()` fills
/// `struct aer_err_info` and `aer_print_error()` prints it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Severity of the error being reported.
    pub severity: Severity,
    /// `PCI_ERR_COR_STATUS` or `PCI_ERR_UNCOR_STATUS`.
    pub status: u32,
    /// The matching mask register.
    pub mask: u32,
    /// `PCI_ERR_CAP_FEP` (uncorrectable only).
    pub first_error: Option<u8>,
    /// The header log when `tlp_header_logged()`.
    pub tlp: Option<TlpLog>,
    /// Advisory non-fatal status accompanying a correctable report.
    pub anfe_status: u32,
}

impl Report {
    /// The unmasked error bits (`info->status & ~info->mask`).
    #[must_use]
    pub const fn unmasked(&self) -> u32 {
        self.status & !self.mask
    }
    /// Each set, unmasked bit with its name, agent and layer, as
    /// `__aer_print_error()` lists them.
    pub fn errors(&self) -> impl Iterator<Item = ErrorLine> + '_ {
        let unmasked = self.unmasked();
        let names: &'static [Option<&'static str>; 32] = match self.severity {
            Severity::Correctable => &CORRECTABLE_NAMES,
            _ => &UNCORRECTABLE_NAMES,
        };
        (0..32u32)
            .filter(move |i| unmasked & (1 << i) != 0)
            .map(move |i| {
                let bit = 1u32 << i;
                let (name, agent, layer) = match names[i as usize] {
                    Some(n) => (n, agent(self.severity, bit), layer(self.severity, bit)),
                    None => ("Unknown Error Bit", Agent::Undefined, Layer::Undefined),
                };
                ErrorLine {
                    bit: i as u8,
                    name,
                    agent,
                    layer,
                    first: self.severity != Severity::Correctable
                        && self.first_error == Some(i as u8),
                }
            })
    }
}

/// One line of `__aer_print_error()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ErrorLine {
    /// Bit position.
    pub bit: u8,
    /// Linux's short name.
    pub name: &'static str,
    /// Agent column.
    pub agent: Agent,
    /// Layer column.
    pub layer: Layer,
    /// Marked `(First)`.
    pub first: bool,
}

impl core::fmt::Display for Report {
    /// `aer_print_error()`'s lines after the device prefix:
    /// `PCIe Bus Error: severity=...`, `error status/mask=...`, one line
    /// per bit, and the header log.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        if self.status == 0 {
            return write!(
                f,
                "PCIe Bus Error: severity={} (Inaccessible)",
                self.severity.as_str()
            );
        }
        writeln!(f, "PCIe Bus Error: severity={}", self.severity.as_str())?;
        writeln!(
            f,
            "  error status/mask={:08x}/{:08x}",
            self.status, self.mask
        )?;
        for e in self.errors() {
            writeln!(
                f,
                "  [{:2}] {:<17} | {:<11} | {:<17}{}",
                e.bit,
                e.name,
                e.agent.as_str(),
                e.layer.as_str(),
                if e.first { " (First)" } else { "" }
            )?;
        }
        if let Some(t) = self.tlp
            && self.severity != Severity::Correctable
        {
            write!(
                f,
                "  TLP Header: {:08x} {:08x} {:08x} {:08x}",
                t.dw[0], t.dw[1], t.dw[2], t.dw[3]
            )?;
        }
        Ok(())
    }
}

/// `PCI_ERR_CAP_FEP(aercc)`.
#[inline]
#[must_use]
pub fn first_error_pointer(aercc: u32) -> u8 {
    ErrCap(aercc).get(ErrCap::FEP) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn classification_matches_linux() {
        assert_eq!(
            agent(Severity::Fatal, PCI_ERR_UNC_COMP_ABORT),
            Agent::Completer
        );
        assert_eq!(
            agent(Severity::NonFatal, PCI_ERR_UNC_COMP_TIME),
            Agent::Requester
        );
        assert_eq!(
            agent(Severity::NonFatal, PCI_ERR_UNC_POISON_BLK),
            Agent::Transmitter
        );
        assert_eq!(agent(Severity::Fatal, PCI_ERR_UNC_SURPDN), Agent::Component);
        assert_eq!(
            agent(Severity::Fatal, PCI_ERR_UNC_MALF_TLP),
            Agent::Receiver
        );
        assert_eq!(
            agent(Severity::Correctable, PCI_ERR_COR_ADV_NFAT),
            Agent::Undefined
        );
        assert_eq!(
            agent(Severity::Correctable, PCI_ERR_COR_REP_TIMER),
            Agent::Transmitter
        );
        assert_eq!(
            layer(Severity::Correctable, PCI_ERR_COR_RCVR),
            Layer::Physical
        );
        assert_eq!(
            layer(Severity::Correctable, PCI_ERR_COR_BAD_TLP),
            Layer::DataLink
        );
        assert_eq!(layer(Severity::Fatal, PCI_ERR_UNC_DLP), Layer::DataLink);
        assert_eq!(layer(Severity::Fatal, PCI_ERR_UNC_INTN), Layer::General);
        assert_eq!(
            layer(Severity::NonFatal, PCI_ERR_UNC_UNSUP),
            Layer::Transaction
        );
        assert_eq!(
            layer(Severity::Correctable, PCI_ERR_COR_ADV_NFAT),
            Layer::Undefined
        );
        assert_eq!(UNCORRECTABLE_NAMES[20], Some("UnsupReq"));
        assert_eq!(CORRECTABLE_NAMES[13], Some("NonFatalErr"));
        assert_eq!(CORRECTABLE_NAMES[1], None);
    }

    #[test]
    fn root_status_decode() {
        let e = root_errors(
            PCI_ERR_ROOT_COR_RCV | PCI_ERR_ROOT_UNCOR_RCV | PCI_ERR_ROOT_FATAL_RCV,
            0x0210_0108,
        );
        assert_eq!(
            e[0],
            Some(RootError {
                severity: Severity::Correctable,
                source_id: 0x0108,
                multi: false
            })
        );
        assert_eq!(
            e[1],
            Some(RootError {
                severity: Severity::Fatal,
                source_id: 0x0210,
                multi: false
            })
        );
        let e = root_errors(PCI_ERR_ROOT_UNCOR_RCV | PCI_ERR_ROOT_MULTI_UNCOR_RCV, 0);
        assert_eq!(e[0].unwrap().severity, Severity::NonFatal);
        assert!(e[0].unwrap().multi);
        assert_eq!(e[1], None);
        assert_eq!(root_errors(0, 0), [None, None]);
    }

    #[test]
    fn anfe_and_header_log() {
        // Unmasked, non-fatal UnsupReq with no NFED: advisory.
        assert_eq!(
            compute_anfe_status(0, PCI_ERR_UNC_UNSUP, 0, 0),
            PCI_ERR_UNC_UNSUP
        );
        // With NFED set: only the always-advisory ones.
        assert_eq!(
            compute_anfe_status(
                PCI_EXP_DEVSTA_NFED,
                PCI_ERR_UNC_UNSUP | PCI_ERR_UNC_UNX_COMP,
                0,
                0
            ),
            PCI_ERR_UNC_UNX_COMP
        );
        // Masked or fatal: never.
        assert_eq!(
            compute_anfe_status(0, PCI_ERR_UNC_UNSUP, PCI_ERR_UNC_UNSUP, 0),
            0
        );
        assert_eq!(
            compute_anfe_status(0, PCI_ERR_UNC_UNSUP, 0, PCI_ERR_UNC_UNSUP),
            0
        );
        assert!(tlp_header_logged(PCI_ERR_UNC_MALF_TLP, 0));
        assert!(!tlp_header_logged(PCI_ERR_UNC_COMP_TIME, 0));
        assert!(tlp_header_logged(
            PCI_ERR_UNC_COMP_TIME,
            PCI_ERR_CAP_COMP_TIME_LOG
        ));
        assert!(!tlp_header_logged(PCI_ERR_UNC_DLP, 0));
        assert_eq!(first_error_pointer(0x0000_00b4), 20);
    }

    #[test]
    fn report_prints_like_aer_print_error() {
        let r = Report {
            severity: Severity::NonFatal,
            status: PCI_ERR_UNC_UNSUP | PCI_ERR_UNC_COMP_TIME | 0x2,
            mask: PCI_ERR_UNC_COMP_TIME,
            first_error: Some(20),
            tlp: Some(TlpLog {
                dw: [0x4000_0001, 0x0000_000f, 0xfee0_0000, 0],
                ..Default::default()
            }),
            anfe_status: 0,
        };
        let s = std::format!("{r}");
        assert!(s.starts_with("PCIe Bus Error: severity=Uncorrectable (Non-Fatal)\n"));
        assert!(s.contains("error status/mask=00104002/00004000"));
        assert!(s.contains("[20] UnsupReq          | Receiver    | Transaction Layer (First)"));
        assert!(s.contains("[ 1] Unknown Error Bit |             |"));
        assert!(!s.contains("CmpltTO"));
        assert!(s.contains("TLP Header: 40000001 0000000f fee00000 00000000"));
        let lines: std::vec::Vec<_> = r.errors().collect();
        assert_eq!(lines.len(), 2);
        let inaccessible = Report { status: 0, ..r };
        assert!(std::format!("{inaccessible}").contains("(Inaccessible)"));
        let cor = Report {
            severity: Severity::Correctable,
            status: PCI_ERR_COR_RCVR,
            mask: 0,
            first_error: None,
            tlp: None,
            anfe_status: 0,
        };
        assert!(
            std::format!("{cor}").contains("[ 0] RxErr             | Receiver    | Physical Layer")
        );
    }

    proptest! {
        #[test]
        fn anfe_is_subset_of_unmasked_nonfatal(devsta: u16, st: u32, mask: u32, sev: u32) {
            let a = compute_anfe_status(devsta, st, mask, sev);
            prop_assert_eq!(a & !(st & !mask & !sev), 0);
            prop_assert_eq!(a & !(AER_ANFE | AER_POSSIBLE_ANFE), 0);
        }

        #[test]
        fn root_errors_source_ids(status: u32, src: u32) {
            let e = root_errors(status, src);
            if let Some(c) = e[0]
                && c.severity == Severity::Correctable {
                    prop_assert_eq!(c.source_id, (src & 0xffff) as u16);
                }
        }
    }
}
