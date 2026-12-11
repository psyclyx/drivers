//! The scenario list. Milestone 1 scenarios need no driver crate; milestone
//! 2 scenarios live in feature-gated submodules.

use crate::runner::Scenario;

#[cfg(feature = "ahci")]
mod ahci;
#[cfg(feature = "arm-timer")]
mod arm_timer;
#[cfg(any(feature = "e1000e", feature = "igb", feature = "virtio"))]
mod arp;
pub mod basics;
#[cfg(feature = "bochs")]
mod bochs;
#[cfg(feature = "e1000e")]
mod e1000e;
#[cfg(feature = "gic")]
mod gic;
#[cfg(feature = "hda")]
mod hda;
#[cfg(feature = "igb")]
mod igb;
#[cfg(feature = "nvme")]
mod nvme;
#[cfg(feature = "pci")]
mod pci;
#[cfg(feature = "pl011")]
mod pl011;
#[cfg(feature = "pl031")]
mod pl031;
#[cfg(feature = "ufs")]
mod ufs;
#[cfg(feature = "usb")]
mod usb;
#[cfg(feature = "usb-classes")]
mod usb_classes;
#[cfg(feature = "virtio")]
mod virtio;
#[cfg(feature = "virtio")]
mod virtio_extra;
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
    #[cfg(feature = "usb")]
    Scenario {
        name: "usb_storage_and_keyboard",
        run: usb::storage_and_keyboard,
    },
    #[cfg(feature = "usb-classes")]
    Scenario {
        name: "usb_uas_streams",
        run: usb_classes::uas_streams,
    },
    #[cfg(feature = "usb-classes")]
    Scenario {
        name: "usb_audio_playback",
        run: usb_classes::audio_playback,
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
    #[cfg(feature = "igb")]
    Scenario {
        name: "igb_arp_roundtrip",
        run: igb::arp_roundtrip,
    },
    #[cfg(feature = "hda")]
    Scenario {
        name: "hda_playback",
        run: hda::playback,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_blk_roundtrip",
        run: virtio::blk_roundtrip,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_blk_packed_roundtrip",
        run: virtio::blk_packed_roundtrip,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_net_arp_roundtrip",
        run: virtio::net_arp_roundtrip,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_mmio_rng",
        run: virtio_extra::mmio_rng,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_mmio_blk_roundtrip",
        run: virtio_extra::mmio_blk_roundtrip,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_rng_read",
        run: virtio_extra::rng_read,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_console_write",
        run: virtio_extra::console_write,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_scsi_roundtrip",
        run: virtio_extra::scsi_roundtrip,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_input_probe",
        run: virtio_extra::input_probe,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_balloon_inflate",
        run: virtio_extra::balloon_inflate,
    },
    #[cfg(feature = "virtio")]
    Scenario {
        name: "virtio_gpu_scanout",
        run: virtio_extra::gpu_scanout,
    },
    #[cfg(feature = "arm-timer")]
    Scenario {
        name: "arm_timer_oneshot",
        run: arm_timer::oneshot,
    },
    #[cfg(feature = "pl031")]
    Scenario {
        name: "pl031_rtc",
        run: pl031::rtc,
    },
    #[cfg(feature = "pl011")]
    Scenario {
        name: "pl011_loopback",
        run: pl011::loopback,
    },
    #[cfg(feature = "gic")]
    Scenario {
        name: "gic_timer_irq",
        run: gic::timer_irq,
    },
    #[cfg(feature = "pci")]
    Scenario {
        name: "pci_port_services",
        run: pci::port_services,
    },
    #[cfg(feature = "ufs")]
    Scenario {
        name: "ufs_legacy_roundtrip",
        run: ufs::legacy_roundtrip,
    },
    #[cfg(feature = "ufs")]
    Scenario {
        name: "ufs_mcq_roundtrip",
        run: ufs::mcq_roundtrip,
    },
    #[cfg(feature = "bochs")]
    Scenario {
        name: "bochs_display",
        run: bochs::display,
    },
];
