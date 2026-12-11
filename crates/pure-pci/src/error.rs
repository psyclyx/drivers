//! Everything that can go wrong, as data. Linux reports `-ENOTTY`,
//! `-EIO`, `-EINVAL`, `-EBUSY`; here every failure is a value the caller
//! can match on.

use pure_hw::{Timeout, WaitError};

use crate::bus::Bdf;
use crate::wire::pm::PowerState;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read all ones: the function is no longer on the bus
    /// (`PCI_POSSIBLE_ERROR`, `pci_dev_is_disconnected()`).
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The function lacks what the operation needs.
    Unsupported(Unsupported),
    /// `pci_dev_wait()` gave up: "not ready after reset; giving up"
    /// (`-ENOTTY`).
    NotReady {
        /// What was reset.
        after: Reset,
    },
    /// `pciehp_check_link_status()`: the link did not come up, or came up
    /// untrained (`LNKSTA.LT` set or no lanes).
    LinkDown,
    /// `pciehp`: `PCI_EXP_SLTSTA_PFD` or the sticky power fault.
    PowerFault,
    /// `pciehp_check_link_status()`: link up but no function 0 behind it.
    NoDevice,
    /// `__pciehp_enable_slot()`: the MRL is open (`-ENODEV`).
    LatchOpen,
    /// `pci_set_low_power_state()`/`pci_power_up()`: the function refused
    /// the state ("Refused to change power state").
    PowerStateRefused {
        /// What was asked.
        wanted: PowerState,
        /// What it reads.
        actual: PowerState,
    },
    /// `dpc_wait_rp_inactive()`: "root port still busy" (`-EBUSY`).
    RootPortBusy,
    /// `pci_std_update_resource()`: a BAR read back differently from what
    /// was written ("error updating").
    BarMismatch {
        /// Which function.
        bdf: Bdf,
        /// Which BAR (0..6, 6 = ROM).
        bar: u8,
    },
    /// `sriov_enable()`: `-ENOMEM`/`-EIO` conditions spelled out.
    Sriov(SriovError),
    /// `pcie_write_cmd()` saw `SLTCTL` read all ones ("no response from
    /// device").
    NoResponse,
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A vendor id that is not a Configuration Request Retry Status
    /// (`pci_bus_wait_rrs()`).
    VendorId,
    /// `PCI_EXP_DEVSTA_TRPND` to clear (`pci_wait_for_pending_transaction()`).
    TransactionsPending,
    /// `PCI_AF_STATUS_TP` to clear.
    AfTransactionPending,
    /// `PCI_EXP_LNKSTA_DLLLA` to read `active` (`pcie_wait_for_link()`).
    LinkActive {
        /// Waiting for active (true) or inactive.
        active: bool,
    },
    /// `PCI_EXP_LNKSTA_LT` to clear (`pcie_retrain_link()`).
    LinkTraining,
    /// `PCI_EXP_SLTSTA_CC` after a slot command (`pcie_wait_cmd()`).
    CommandCompleted,
    /// `PCI_EXP_SLTSTA_PDS` after link up (`pcie_wait_for_presence()`).
    Presence,
    /// `PCI_EXP_DPC_RP_BUSY` to clear (`dpc_wait_rp_inactive()`).
    RootPortIdle,
    /// `PCI_EXP_DPC_STATUS_TRIGGER` to clear (`dpc_completed()`).
    DpcTriggerClear,
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::VendorId => f.write_str("a non-RRS vendor id"),
            Wait::TransactionsPending => f.write_str("DEVSTA.TRPND to clear"),
            Wait::AfTransactionPending => f.write_str("AF_STATUS.TP to clear"),
            Wait::LinkActive { active: true } => f.write_str("LNKSTA.DLLLA to set"),
            Wait::LinkActive { active: false } => f.write_str("LNKSTA.DLLLA to clear"),
            Wait::LinkTraining => f.write_str("LNKSTA.LT to clear"),
            Wait::CommandCompleted => f.write_str("SLTSTA.CC"),
            Wait::Presence => f.write_str("SLTSTA.PDS"),
            Wait::RootPortIdle => f.write_str("DPC_STATUS.RP_BUSY to clear"),
            Wait::DpcTriggerClear => f.write_str("DPC_STATUS.TRIGGER to clear"),
        }
    }
}

/// Which reset `NotReady` followed (`pci_dev_wait()`'s `reset_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reset {
    /// `"FLR"`.
    Flr,
    /// `"AF_FLR"`.
    AfFlr,
    /// `"PM D3hot->D0"`.
    PmD3hotToD0,
    /// `"power up D3hot->D0uninitialized"`.
    PowerUp,
    /// `"bus reset"`.
    BusReset,
    /// `"DPC"`.
    Dpc,
}

impl Reset {
    /// Linux's `reset_type` string.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Reset::Flr => "FLR",
            Reset::AfFlr => "AF_FLR",
            Reset::PmD3hotToD0 => "PM D3hot->D0",
            Reset::PowerUp => "power up D3hot->D0uninitialized",
            Reset::BusReset => "bus reset",
            Reset::Dpc => "DPC",
        }
    }
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A BAR, ROM or window index out of range.
    BarIndex(u8),
    /// A Max_Payload_Size or Max_Read_Request_Size that is not a power
    /// of two in `128..=4096` (`pcie_set_mps()`: `-EINVAL`), or one above
    /// what the device supports.
    Mps(u32),
    /// An MSI vector count outside `1..=32` or above the capability's.
    MsiVectors(u16),
    /// An MSI-X entry index beyond the table.
    MsixEntry(u16),
    /// A power transition the rules forbid (`pci_set_low_power_state()`).
    PowerTransition {
        /// From.
        from: PowerState,
        /// To.
        to: PowerState,
    },
    /// A bus number range or a window the caller gave that is malformed.
    Range,
    /// The topology store is full (`Topology::<N>` ran out of slots).
    TopologyFull,
    /// A VF count outside `1..=total_vfs` (or above `initial_vfs` without
    /// VF migration), `sriov_enable()`'s `-EINVAL`.
    VfCount(u16),
}

/// Something the function does not have.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// No PCI Express capability.
    NotPcie,
    /// No `PCI_EXP_DEVCAP_FLR`, or the AF capability lacks FLR.
    Flr,
    /// No power management capability (or an unsupported version).
    PowerManagement,
    /// No MSI capability.
    Msi,
    /// No MSI-X capability.
    Msix,
    /// No AER capability.
    Aer,
    /// Not a root port / event collector (no root error registers).
    NotRootPort,
    /// No slot registers (not a downstream port with `PCI_EXP_FLAGS_SLOT`).
    Slot,
    /// No DPC capability.
    Dpc,
    /// No SR-IOV capability.
    Sriov,
    /// No L1 PM Substates capability.
    L1ss,
    /// No PTM capability, or a role the port type may not take.
    Ptm,
    /// A D-state the capability does not list (`PCI_PM_CAP_D1/D2`).
    PowerState(PowerState),
    /// `pci_pm_reset()`: `PCI_PM_CTRL_NO_SOFT_RESET` means D3hot→D0 does
    /// not reset.
    PmReset,
    /// Not a bridge (no secondary bus to reset).
    NotBridge,
}

/// `sriov_enable()`'s refusals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SriovError {
    /// `PCI_SRIOV_INITIAL_VF` is inconsistent with `TOTAL_VF` (`-EIO`).
    BadInitialVfs,
    /// VFs already enabled (`-EINVAL`).
    AlreadyEnabled,
    /// The last VF's bus is beyond the bridge's subordinate bus.
    BusOutOfRange,
    /// `PCI_SRIOV_VF_OFFSET`/`STRIDE` read as zero (`compute_max_vf_buses()`).
    BadOffsetStride,
    /// A VF BAR is not page aligned, or `PCI_SRIOV_SUP_PGSIZE` has nothing
    /// the system can use (`sriov_init()`: `-EIO`).
    BadPageSize,
    /// Not every VF BAR has memory assigned ("not enough MMIO resources").
    BarsUnassigned,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}
impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}
impl From<SriovError> for Error {
    fn from(e: SriovError) -> Self {
        Error::Sriov(e)
    }
}

impl Error {
    /// A [`WaitError`] from polling for `what`.
    #[must_use]
    pub fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Timeout(timeout) => Error::Timeout {
                waiting_for: what,
                timeout,
            },
            WaitError::Gone => Error::ControllerGone,
        }
    }
    /// A [`Timeout`] from polling for `what`.
    #[must_use]
    pub fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("function not responding (registers read all ones)")
            }
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(u) => write!(f, "not supported: {u:?}"),
            Error::NotReady { after } => write!(f, "not ready after {}; giving up", after.as_str()),
            Error::LinkDown => f.write_str("link did not train"),
            Error::PowerFault => f.write_str("slot power fault"),
            Error::NoDevice => f.write_str("no device found behind the slot"),
            Error::LatchOpen => f.write_str("slot latch open"),
            Error::PowerStateRefused { wanted, actual } => {
                write!(
                    f,
                    "refused to change power state to {wanted} (reads {actual})"
                )
            }
            Error::RootPortBusy => f.write_str("root port still busy"),
            Error::BarMismatch { bdf, bar } => write!(f, "{bdf} BAR {bar}: error updating"),
            Error::Sriov(e) => write!(f, "SR-IOV: {e:?}"),
            Error::NoResponse => f.write_str("no response from device"),
        }
    }
}

impl core::error::Error for Error {}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;

    #[test]
    fn display_and_conversions() {
        let e = Error::from_wait(Wait::LinkActive { active: true }, WaitError::Gone);
        assert_eq!(e, Error::ControllerGone);
        let t = Timeout {
            after: Duration::from_millis(1000),
        };
        let e = Error::from_wait(Wait::CommandCompleted, WaitError::Timeout(t));
        assert_eq!(e, Error::timed_out(Wait::CommandCompleted, t));
        assert!(std::format!("{e}").contains("SLTSTA.CC"));
        assert!(std::format!("{}", Error::NotReady { after: Reset::Flr }).contains("FLR"));
        assert_eq!(
            Error::from(Invalid::Mps(100)),
            Error::Invalid(Invalid::Mps(100))
        );
        assert_eq!(
            Error::from(Unsupported::Msi),
            Error::Unsupported(Unsupported::Msi)
        );
        assert_eq!(
            Error::from(SriovError::BusOutOfRange),
            Error::Sriov(SriovError::BusOutOfRange)
        );
        for w in [
            Wait::VendorId,
            Wait::TransactionsPending,
            Wait::AfTransactionPending,
            Wait::LinkActive { active: false },
            Wait::LinkTraining,
            Wait::Presence,
            Wait::RootPortIdle,
            Wait::DpcTriggerClear,
        ] {
            assert_ne!(std::format!("{w}"), "");
        }
        let s = std::format!(
            "{}",
            Error::PowerStateRefused {
                wanted: PowerState::D3hot,
                actual: PowerState::D0
            }
        );
        assert!(s.contains("D3hot") && s.contains("D0"));
        assert!(
            std::format!(
                "{}",
                Error::BarMismatch {
                    bdf: Bdf::new(1, 0, 0),
                    bar: 2
                }
            )
            .contains("01:00.0")
        );
    }
}
