//! Everything that can go wrong, as data. Linux reports `-ENOTTY`,
//! `-EIO`, `-EINVAL`, `-EBUSY`; here every failure is a value the caller
//! can match on, in the shared `hw::Error` shape: a timed-out wait names
//! what it waited for ([`Wait`]), a function that reads all ones is
//! `Error::Gone` (`PCI_POSSIBLE_ERROR`, `pci_dev_is_disconnected()`), and
//! what the hardware refused is a [`Fault`].

use crate::bus::Bdf;
use crate::wire::pm::PowerState;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// A vendor id that is not a Configuration Request Retry Status
        /// (`pci_bus_wait_rrs()`).
        VendorId => "a non-RRS vendor id",
        /// The function to answer configuration requests again
        /// (`pci_dev_wait()`: "not ready after {reset}; giving up").
        Ready(Reset) => "the function to answer after {}",
        /// `PCI_EXP_DEVSTA_TRPND` to clear (`pci_wait_for_pending_transaction()`).
        TransactionsPending => "DEVSTA.TRPND to clear",
        /// `PCI_AF_STATUS_TP` to clear.
        AfTransactionPending => "AF_STATUS.TP to clear",
        /// `PCI_EXP_LNKSTA_DLLLA` to read `active` (`pcie_wait_for_link()`).
        LinkActive { active: bool } => "LNKSTA.DLLLA to read {active}",
        /// `PCI_EXP_LNKSTA_LT` to clear (`pcie_retrain_link()`).
        LinkTraining => "LNKSTA.LT to clear",
        /// `PCI_EXP_SLTSTA_CC` after a slot command (`pcie_wait_cmd()`).
        CommandCompleted => "SLTSTA.CC",
        /// `PCI_EXP_SLTSTA_PDS` after link up (`pcie_wait_for_presence()`).
        Presence => "SLTSTA.PDS",
        /// `PCI_EXP_DPC_RP_BUSY` to clear (`dpc_wait_rp_inactive()`: "root
        /// port still busy", `-EBUSY`).
        RootPortIdle => "DPC_STATUS.RP_BUSY to clear",
        /// `PCI_EXP_DPC_STATUS_TRIGGER` to clear (`dpc_completed()`).
        DpcTriggerClear => "DPC_STATUS.TRIGGER to clear",
    }

    /// Arguments the caller passed that the core rejects.
    pub enum Invalid {
        /// A BAR, ROM or window index out of range.
        BarIndex(u8) => "no BAR {}",
        /// A Max_Payload_Size or Max_Read_Request_Size that is not a power
        /// of two in `128..=4096` (`pcie_set_mps()`: `-EINVAL`), or one
        /// above what the device supports.
        Mps(u32) => "payload size {} bytes",
        /// An MSI vector count outside `1..=32` or above the capability's.
        MsiVectors(u16) => "{} MSI vectors",
        /// An MSI-X entry index beyond the table.
        MsixEntry(u16) => "no MSI-X entry {}",
        /// A power transition the rules forbid (`pci_set_low_power_state()`).
        PowerTransition { from: PowerState, to: PowerState } => "power transition {from} -> {to}",
        /// A bus number range or a window the caller gave that is malformed.
        Range => "malformed bus or address range",
        /// The topology store is full (`Topology::<N>` ran out of slots).
        TopologyFull => "topology store full",
        /// A VF count outside `1..=total_vfs` (or above `initial_vfs`
        /// without VF migration), `sriov_enable()`'s `-EINVAL`.
        VfCount(u16) => "{} VFs",
        /// `sriov_enable()`: VFs are already enabled (`-EINVAL`).
        SriovEnabled => "VFs already enabled",
        /// `sriov_enable()`: the last VF's bus is beyond the bridge's
        /// subordinate bus ("can't enable VFs (bus out of range)").
        SriovBusRange => "VFs would sit beyond the bus range",
    }

    /// Something the function does not have.
    pub enum Unsupported {
        /// No PCI Express capability.
        NotPcie => "not PCI Express",
        /// No `PCI_EXP_DEVCAP_FLR`, or the AF capability lacks FLR.
        Flr => "function level reset",
        /// No power management capability (or an unsupported version).
        PowerManagement => "power management",
        /// No MSI capability.
        Msi => "MSI",
        /// No MSI-X capability.
        Msix => "MSI-X",
        /// MSI and MSI-X are ruled out by a quirk on the function, a
        /// bridge above it or the chipset (`Quirks::NO_MSI`,
        /// `pci_msi_supported()`).
        MsiQuirk => "MSI disabled by a chipset quirk",
        /// No AER capability.
        Aer => "AER",
        /// Not a root port / event collector (no root error registers).
        NotRootPort => "not a root port",
        /// No slot registers (not a downstream port with `PCI_EXP_FLAGS_SLOT`).
        Slot => "no slot",
        /// No DPC capability.
        Dpc => "DPC",
        /// No SR-IOV capability.
        Sriov => "SR-IOV",
        /// No L1 PM Substates capability.
        L1ss => "L1 PM Substates",
        /// No PTM capability, or a role the port type may not take.
        Ptm => "PTM",
        /// A D-state the capability does not list (`PCI_PM_CAP_D1/D2`).
        PowerState(PowerState) => "power state {}",
        /// `pci_pm_reset()`: `PCI_PM_CTRL_NO_SOFT_RESET` means D3hot→D0
        /// does not reset.
        PmReset => "PM reset (NO_SOFT_RESET)",
        /// Not a bridge (no secondary bus to reset).
        NotBridge => "not a bridge",
    }

    /// What the hardware refused or reported.
    pub enum Fault {
        /// `pciehp_check_link_status()`: the link did not come up, or came
        /// up untrained (`LNKSTA.LT` set or no lanes).
        LinkDown => "link did not train",
        /// `pciehp`: `PCI_EXP_SLTSTA_PFD` or the sticky power fault.
        PowerFault => "slot power fault",
        /// `pciehp_check_link_status()`: link up but no function 0 behind it.
        NoDevice => "no device found behind the slot",
        /// `__pciehp_enable_slot()`: the MRL is open (`-ENODEV`).
        LatchOpen => "slot latch open",
        /// `pci_set_low_power_state()`/`pci_power_up()`: the function
        /// refused the state ("Refused to change power state").
        PowerStateRefused { wanted: PowerState, actual: PowerState } =>
            "refused to change power state to {wanted} (reads {actual})",
        /// `pci_std_update_resource()`: a BAR read back differently from
        /// what was written ("error updating").
        BarMismatch { bdf: Bdf, bar: u8 } => "{bdf} BAR {bar}: error updating",
        /// `sriov_init()`: `PCI_SRIOV_INITIAL_VF` is inconsistent with
        /// `TOTAL_VF` (`-EIO`).
        SriovInitialVfs => "SR-IOV InitialVFs inconsistent with TotalVFs",
        /// `compute_max_vf_buses()`: `PCI_SRIOV_VF_OFFSET`/`STRIDE` read as zero.
        SriovOffsetStride => "SR-IOV VF offset or stride is zero",
        /// `sriov_init()`: a VF BAR is not page aligned, or
        /// `PCI_SRIOV_SUP_PGSIZE` has nothing the system can use (`-EIO`).
        SriovPageSize => "SR-IOV supports no usable page size",
    }
}

/// Which reset a [`Wait::Ready`] followed (`pci_dev_wait()`'s `reset_type`).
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

impl core::fmt::Display for Reset {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Timeout;
    use hw::error::Kind;
    use hw::time::ms;
    use hw::wait::Waited;

    #[test]
    fn display_and_conversions() {
        let e: Error = Waited::Gone {
            what: Wait::LinkActive { active: true },
        }
        .into();
        assert_eq!(e, Error::Gone);
        let t = Timeout::new(ms(1000));
        let e: Error = Waited::TimedOut {
            what: Wait::CommandCompleted,
            timeout: t,
        }
        .into();
        assert_eq!(e.kind(), Kind::Timeout);
        assert!(std::format!("{e}").contains("SLTSTA.CC"));
        let e = Error::Timeout {
            waiting_for: Wait::Ready(Reset::Flr),
            timeout: t,
        };
        assert!(std::format!("{e}").contains("after FLR"));
        assert_eq!(
            Error::from(Invalid::Mps(100)),
            Error::Invalid(Invalid::Mps(100))
        );
        assert_eq!(
            Error::from(Unsupported::Msi),
            Error::Unsupported(Unsupported::Msi)
        );
        assert_eq!(
            Error::from(Fault::SriovPageSize).kind(),
            hw::error::Kind::Device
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
            Error::from(Fault::PowerStateRefused {
                wanted: PowerState::D3hot,
                actual: PowerState::D0
            })
        );
        assert!(s.contains("D3hot") && s.contains("D0"));
        assert!(
            std::format!(
                "{}",
                Error::from(Fault::BarMismatch {
                    bdf: Bdf::new(1, 0, 0),
                    bar: 2
                })
            )
            .contains("01:00.0")
        );
    }
}
