//! The scenario list. The basics need no driver crate; driver scenarios
//! live in feature-gated submodules.

use crate::runner::Scenario;

#[cfg(feature = "ahci")]
mod ahci;
#[cfg(feature = "apic")]
mod apic;
#[cfg(any(feature = "e1000e", feature = "virtio"))]
mod arp;
pub mod basics;
#[cfg(feature = "bochs")]
mod bochs;
#[cfg(feature = "e1000e")]
mod e1000e;
#[cfg(feature = "hda")]
mod hda;
#[cfg(feature = "hpet")]
mod hpet;
#[cfg(feature = "i2c-i801")]
mod i2c_i801;
#[cfg(feature = "i8042")]
mod i8042;
#[cfg(feature = "ipmi")]
mod ipmi;
#[cfg(feature = "nvme")]
mod nvme;
#[cfg(feature = "pit")]
mod pit;
#[cfg(feature = "rtc-cmos")]
mod rtc_cmos;
#[cfg(feature = "sdhci")]
mod sdhci;
#[cfg(feature = "tpm")]
mod tpm;
#[cfg(feature = "uart8250")]
mod uart8250;
#[cfg(feature = "virtio")]
mod virtio;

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
        name: "pci_config_mechanisms_agree",
        run: basics::pci_config_mechanisms_agree,
    },
    Scenario {
        name: "nvme_registers",
        run: basics::nvme_registers,
    },
    Scenario {
        name: "platform_registers",
        run: basics::platform_registers,
    },
    #[cfg(feature = "pit")]
    Scenario {
        name: "pit_clockevent_and_calibration",
        run: pit::clockevent_and_calibration,
    },
    #[cfg(feature = "hpet")]
    Scenario {
        name: "hpet_clockevent",
        run: hpet::clockevent,
    },
    #[cfg(feature = "apic")]
    Scenario {
        name: "apic_ioapic_timer_ipi_delivery",
        run: apic::delivery,
    },
    #[cfg(feature = "rtc-cmos")]
    Scenario {
        name: "rtc_cmos_clock_alarm_nvram",
        run: rtc_cmos::clock_alarm_nvram,
    },
    #[cfg(feature = "i8042")]
    Scenario {
        name: "i8042_keyboard_and_mouse",
        run: i8042::keyboard_and_mouse,
    },
    #[cfg(feature = "ipmi")]
    Scenario {
        name: "ipmi_device_id_kcs_and_bt",
        run: ipmi::device_id_kcs_and_bt,
    },
    #[cfg(feature = "i2c-i801")]
    Scenario {
        name: "i2c_i801_spd_eeprom",
        run: i2c_i801::spd_eeprom,
    },
    #[cfg(feature = "tpm")]
    Scenario {
        name: "tpm_startup_random_extend",
        run: tpm::startup_random_extend,
    },
    #[cfg(feature = "uart8250")]
    Scenario {
        name: "uart8250_loopback_roundtrip",
        run: uart8250::loopback_roundtrip,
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
    #[cfg(feature = "sdhci")]
    Scenario {
        name: "sdhci_sd_roundtrip",
        run: sdhci::sd_roundtrip,
    },
    #[cfg(feature = "bochs")]
    Scenario {
        name: "bochs_vga_ports",
        run: bochs::vga_ports,
    },
];
