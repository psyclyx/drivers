//! Downstream Port Containment decode (`pcie/dpc.c`): the trigger reason
//! of `dpc_process_error()`, the RP PIO error names and log, and
//! `pci_dpc_init()`'s log-size computation.

use crate::regs::{
    DpcCap, DpcStatus, ExpFlags, PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE,
    PCI_EXP_DPC_STATUS_TRIGGER_RSN_IN_EXT, PCI_EXP_DPC_STATUS_TRIGGER_RSN_NFE,
    PCI_EXP_DPC_STATUS_TRIGGER_RSN_RP_PIO, PCI_EXP_DPC_STATUS_TRIGGER_RSN_SW_TRIGGER,
    PCI_EXP_DPC_STATUS_TRIGGER_RSN_UNCOR, PCIE_STD_MAX_TLP_HEADERLOG, PCIE_STD_NUM_TLP_HEADERLOG,
};

/// Why containment was triggered (`PCI_EXP_DPC_STATUS_TRIGGER_RSN` and
/// its extension).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggerReason {
    /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_UNCOR`: an unmasked uncorrectable
    /// error was detected by the port itself.
    UncorrectableError,
    /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_NFE`: `ERR_NONFATAL` received from
    /// the routing id in `PCI_EXP_DPC_SOURCE_ID`.
    ErrNonFatal,
    /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE`: `ERR_FATAL` received.
    ErrFatal,
    /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_RP_PIO`.
    RpPio,
    /// `PCI_EXP_DPC_STATUS_TRIGGER_RSN_SW_TRIGGER`.
    SoftwareTrigger,
    /// A reserved extension encoding.
    Reserved(u16),
}

impl TriggerReason {
    /// Decode `PCI_EXP_DPC_STATUS`.
    #[must_use]
    pub const fn decode(status: u16) -> Self {
        match status & 0x0006 {
            PCI_EXP_DPC_STATUS_TRIGGER_RSN_UNCOR => TriggerReason::UncorrectableError,
            PCI_EXP_DPC_STATUS_TRIGGER_RSN_NFE => TriggerReason::ErrNonFatal,
            PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE => TriggerReason::ErrFatal,
            _ => match status & 0x0060 {
                PCI_EXP_DPC_STATUS_TRIGGER_RSN_RP_PIO => TriggerReason::RpPio,
                PCI_EXP_DPC_STATUS_TRIGGER_RSN_SW_TRIGGER => TriggerReason::SoftwareTrigger,
                ext => TriggerReason::Reserved(ext),
            },
        }
    }
    /// Does the reason carry a source id (`ERR_FATAL`/`ERR_NONFATAL`)?
    #[must_use]
    pub const fn has_source(self) -> bool {
        matches!(self, TriggerReason::ErrNonFatal | TriggerReason::ErrFatal)
    }
    /// The encoding (`status & (TRIGGER_RSN | TRIGGER_RSN_EXT)`).
    #[must_use]
    pub const fn encode(self) -> u16 {
        match self {
            TriggerReason::UncorrectableError => PCI_EXP_DPC_STATUS_TRIGGER_RSN_UNCOR,
            TriggerReason::ErrNonFatal => PCI_EXP_DPC_STATUS_TRIGGER_RSN_NFE,
            TriggerReason::ErrFatal => PCI_EXP_DPC_STATUS_TRIGGER_RSN_FE,
            TriggerReason::RpPio => {
                PCI_EXP_DPC_STATUS_TRIGGER_RSN_IN_EXT | PCI_EXP_DPC_STATUS_TRIGGER_RSN_RP_PIO
            }
            TriggerReason::SoftwareTrigger => {
                PCI_EXP_DPC_STATUS_TRIGGER_RSN_IN_EXT | PCI_EXP_DPC_STATUS_TRIGGER_RSN_SW_TRIGGER
            }
            TriggerReason::Reserved(e) => PCI_EXP_DPC_STATUS_TRIGGER_RSN_IN_EXT | (e & 0x60),
        }
    }
}

/// `rp_pio_error_string[]`, indexed by bit.
pub const RP_PIO_ERROR_NAMES: [Option<&str>; 19] = [
    Some("Configuration Request received UR Completion"),
    Some("Configuration Request received CA Completion"),
    Some("Configuration Request Completion Timeout"),
    None,
    None,
    None,
    None,
    None,
    Some("I/O Request received UR Completion"),
    Some("I/O Request received CA Completion"),
    Some("I/O Request Completion Timeout"),
    None,
    None,
    None,
    None,
    None,
    Some("Memory Request received UR Completion"),
    Some("Memory Request received CA Completion"),
    Some("Memory Request Completion Timeout"),
];

/// `pci_dpc_init()`: the RP PIO log size in dwords, if the port has root
/// port extensions and the size is valid (`PCIE_STD_NUM_TLP_HEADERLOG ..=
/// PCIE_STD_MAX_TLP_HEADERLOG + 1`). `exp_flags` is `PCI_EXP_FLAGS` (flit
/// mode adds bit 4 of the size).
#[must_use]
pub fn rp_pio_log_size(dpc_cap: u16, exp_flags: u16) -> Option<u8> {
    let cap = DpcCap(dpc_cap);
    if !cap.is_set(DpcCap::RP_EXT) {
        return None;
    }
    let mut size = cap.get(DpcCap::RP_PIO_LOG_SIZE) as u8;
    if ExpFlags(exp_flags).is_set(ExpFlags::FLIT) {
        size += (cap.get(DpcCap::RP_PIO_LOG_SIZE4) as u8) << 4;
    }
    if !(PCIE_STD_NUM_TLP_HEADERLOG..=PCIE_STD_MAX_TLP_HEADERLOG + 1).contains(&size) {
        return None;
    }
    Some(size)
}

/// The RP PIO error registers `dpc_process_rp_pio_error()` reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RpPioError {
    /// `PCI_EXP_DPC_RP_PIO_STATUS`.
    pub status: u32,
    /// `PCI_EXP_DPC_RP_PIO_MASK`.
    pub mask: u32,
    /// `PCI_EXP_DPC_RP_PIO_SEVERITY`.
    pub severity: u32,
    /// `PCI_EXP_DPC_RP_PIO_SYSERROR`.
    pub syserror: u32,
    /// `PCI_EXP_DPC_RP_PIO_EXCEPTION`.
    pub exception: u32,
    /// `PCI_EXP_DPC_RP_PIO_FEP` from the status word.
    pub first_error: u8,
    /// `PCI_EXP_DPC_RP_PIO_HEADER_LOG` (when the log size allows).
    pub header_log: Option<[u32; 4]>,
    /// `PCI_EXP_DPC_RP_PIO_IMPSPEC_LOG` (when the log size allows).
    pub impspec_log: Option<u32>,
}

impl RpPioError {
    /// The unmasked error bits with their names, as Linux prints them.
    pub fn errors(&self) -> impl Iterator<Item = (u8, &'static str, bool)> + '_ {
        let unmasked = self.status & !self.mask;
        (0..RP_PIO_ERROR_NAMES.len() as u8)
            .filter(move |i| unmasked & (1 << i) != 0)
            .filter_map(move |i| {
                RP_PIO_ERROR_NAMES[i as usize].map(|n| (i, n, self.first_error == i))
            })
    }
}

/// `PCI_EXP_DPC_RP_PIO_FEP` from `PCI_EXP_DPC_STATUS`.
#[inline]
#[must_use]
pub fn first_error_pointer(status: u16) -> u8 {
    DpcStatus(status).get(DpcStatus::RP_PIO_FEP) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn reasons() {
        assert_eq!(
            TriggerReason::decode(0x0001),
            TriggerReason::UncorrectableError
        );
        assert_eq!(TriggerReason::decode(0x0003), TriggerReason::ErrNonFatal);
        assert_eq!(TriggerReason::decode(0x0005), TriggerReason::ErrFatal);
        assert_eq!(TriggerReason::decode(0x0007), TriggerReason::RpPio);
        assert_eq!(
            TriggerReason::decode(0x0027),
            TriggerReason::SoftwareTrigger
        );
        assert_eq!(TriggerReason::decode(0x0047), TriggerReason::Reserved(0x40));
        assert!(TriggerReason::ErrFatal.has_source());
        assert!(!TriggerReason::RpPio.has_source());
        assert_eq!(first_error_pointer(0x1200), 0x12);
    }

    #[test]
    fn log_sizes() {
        // RP ext, size 4.
        assert_eq!(rp_pio_log_size(0x0420, 0), Some(4));
        // No RP ext.
        assert_eq!(rp_pio_log_size(0x0400, 0), None);
        // Size 2: invalid.
        assert_eq!(rp_pio_log_size(0x0220, 0), None);
        // Flit mode adds bit 4: 0x2000 | size 3 -> 19 (valid, max + 1).
        assert_eq!(rp_pio_log_size(0x2320, 0x8000), Some(19));
        assert_eq!(rp_pio_log_size(0x2420, 0x8000), None);
        assert_eq!(rp_pio_log_size(0x2320, 0), None);
    }

    #[test]
    fn rp_pio_names() {
        let e = RpPioError {
            status: 0x0004_0005,
            mask: 0x0000_0004,
            first_error: 18,
            ..Default::default()
        };
        let v: std::vec::Vec<_> = e.errors().collect();
        assert_eq!(
            v,
            [
                (0, "Configuration Request received UR Completion", false),
                (18, "Memory Request Completion Timeout", true),
            ]
        );
    }

    proptest! {
        #[test]
        fn reason_roundtrip(status: u16) {
            let r = TriggerReason::decode(status);
            prop_assert_eq!(TriggerReason::decode(r.encode()), r);
        }
    }
}
