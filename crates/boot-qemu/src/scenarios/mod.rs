//! The scenario list. Milestone 1 scenarios need no driver crate; milestone
//! 2 scenarios live in feature-gated submodules.

use crate::runner::Scenario;

#[cfg(feature = "ahci")]
mod ahci;
pub mod basics;
#[cfg(feature = "e1000e")]
mod e1000e;
#[cfg(feature = "nvme")]
mod nvme;
#[cfg(feature = "xhci")]
mod xhci;

/// Every scenario, in run order.
pub const ALL: &[Scenario] = &[
    Scenario {
        name: "clock_monotonic",
        run: basics::clock_monotonic,
    },
    Scenario {
        name: "dma_alloc",
        run: basics::dma_alloc,
    },
    Scenario {
        name: "pci_enumerate",
        run: basics::pci_enumerate,
    },
    Scenario {
        name: "nvme_registers",
        run: basics::nvme_registers,
    },
    Scenario {
        name: "xhci_registers",
        run: basics::xhci_registers,
    },
    #[cfg(feature = "selftest-exception")]
    Scenario {
        name: "selftest_exception",
        run: basics::selftest_exception,
    },
    #[cfg(feature = "nvme")]
    Scenario {
        name: "nvme_io_roundtrip",
        run: nvme::io_roundtrip,
    },
    #[cfg(feature = "xhci")]
    Scenario {
        name: "xhci_enumerate_device",
        run: xhci::enumerate_device,
    },
    #[cfg(feature = "ahci")]
    Scenario {
        name: "ahci_ncq_roundtrip",
        run: ahci::ncq_roundtrip,
    },
    #[cfg(feature = "e1000e")]
    Scenario {
        name: "e1000e_arp_roundtrip",
        run: e1000e::arp_roundtrip,
    },
];
