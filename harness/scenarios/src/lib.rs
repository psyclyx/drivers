//! # qemu-scenarios
//!
//! The QEMU scenarios and their runner, shared by the two bare-metal
//! harnesses: `harness/boot-qemu` (aarch64 `virt`) and
//! `harness/boot-qemu-x86` (x86_64 `q35`). A boot crate brings the CPU up,
//! calls [`console::UART`]`.init()` (and on x86 [`clock::calibrate`]),
//! builds a [`Ctx`] with [`bus::bring_up`] over its ECAM, and hands
//! [`ALL`] to [`run_all`]; everything else lives here.
//!
//! ## Where things are
//!
//! * **One file per driver**, named after it: `src/nvme.rs`,
//!   `src/ahci.rs`, `src/gic.rs`, ... Each is behind the cargo feature of
//!   the same name; a scenario only one machine has is also behind its
//!   `target_arch` (see [`ALL`]). `src/basics.rs` checks the harness
//!   itself, `src/arp.rs` is the ARP exchange the NIC scenarios share,
//!   `src/concurrent.rs` brings three controllers up at once.
//! * **Infrastructure:** [`runner`] (the [`Scenario`] table, `fail!`,
//!   `skip!`, `ensure!`), [`ctx`] (what a scenario can reach), [`hal`]
//!   (`QemuHal`, `PollingQemuHal`), [`bus`] (PCI bring-up through
//!   `pure-pci`, BAR mapping), [`dma`] (the bump allocator), [`clock`],
//!   [`console`] (`println!`), [`board`] (the two memory maps).
//!
//! ## Adding a scenario
//!
//! 1. Write `pub fn name(ctx: &mut Ctx) -> Result` in `src/<driver>.rs`.
//! 2. Add `<driver> = ["dep:<driver>"]` (and the optional dependency) to
//!    this crate's `Cargo.toml`, the forwarding feature to the boot
//!    crate(s) that run it, and the feature to `scripts/qemu-run*.sh`.
//! 3. Add the `mod` line and one [`Scenario`] row to [`ALL`] below, behind
//!    the same `cfg`.

#![no_std]

pub mod board;
pub mod bus;
#[cfg_attr(target_arch = "aarch64", path = "clock/aarch64.rs")]
#[cfg_attr(target_arch = "x86_64", path = "clock/x86_64.rs")]
pub mod clock;
pub mod console;
pub mod ctx;
pub mod dma;
pub mod hal;
pub mod metrics;
pub mod mmio;
pub mod runner;
pub mod stack;

pub use ctx::Ctx;
pub use runner::{Failure, Result, Scenario, Summary, run_all};

// `scsi` comes with the virtio, usb and ufs features for the scenarios that
// name SCSI types; a build in which none of those files is compiled (q35:
// the virtio-scsi scenario is virt-only) still links it, so mark it used.
#[cfg(any(feature = "virtio", feature = "usb", feature = "ufs"))]
use scsi as _;

pub mod basics;

#[cfg(feature = "ahci")]
mod ahci;
#[cfg(all(feature = "amd-iommu", target_arch = "x86_64"))]
mod amd_iommu;
#[cfg(all(feature = "apic", target_arch = "x86_64"))]
mod apic;
#[cfg(all(feature = "arm-timer", target_arch = "aarch64"))]
mod arm_timer;
#[cfg(any(feature = "e1000e", feature = "igb", feature = "virtio"))]
mod arp;
#[cfg(feature = "bochs")]
mod bochs;
#[cfg(feature = "concurrent")]
mod concurrent;
#[cfg(feature = "e1000e")]
mod e1000e;
#[cfg(all(feature = "gic", target_arch = "aarch64"))]
mod gic;
#[cfg(feature = "hda")]
mod hda;
#[cfg(all(feature = "hpet", target_arch = "x86_64"))]
mod hpet;
#[cfg(all(feature = "i2c-i801", target_arch = "x86_64"))]
mod i2c_i801;
#[cfg(all(feature = "i8042", target_arch = "x86_64"))]
mod i8042;
#[cfg(feature = "igb")]
mod igb;
#[cfg(all(feature = "intel-iommu", target_arch = "x86_64"))]
mod intel_iommu;
#[cfg(all(feature = "ipmi", target_arch = "x86_64"))]
mod ipmi;
#[cfg(feature = "megaraid-sas")]
mod megaraid_sas;
#[cfg(feature = "nvme")]
mod nvme;
#[cfg(feature = "pci")]
mod pci;
#[cfg(all(feature = "pit", target_arch = "x86_64"))]
mod pit;
#[cfg(all(feature = "pl011", target_arch = "aarch64"))]
mod pl011;
#[cfg(all(feature = "pl031", target_arch = "aarch64"))]
mod pl031;
#[cfg(all(feature = "rtc-cmos", target_arch = "x86_64"))]
mod rtc_cmos;
#[cfg(feature = "sdhci")]
mod sdhci;
#[cfg(all(feature = "smmu-v3", target_arch = "aarch64"))]
mod smmu_v3;
#[cfg(all(feature = "tpm", target_arch = "x86_64"))]
mod tpm;
#[cfg(all(feature = "uart8250", target_arch = "x86_64"))]
mod uart8250;
#[cfg(feature = "ufs")]
mod ufs;
#[cfg(feature = "usb")]
mod usb;
#[cfg(feature = "usb-classes")]
mod usb_classes;
#[cfg(feature = "virtio")]
mod virtio;
#[cfg(all(feature = "virtio", target_arch = "aarch64"))]
mod virtio_extra;
#[cfg(feature = "xhci")]
mod xhci;

/// A [`Scenario`] row: `scenario!(name, path)`.
macro_rules! scenario {
    ($name:literal, $run:path) => {
        Scenario {
            name: $name,
            run: $run,
        }
    };
}

/// Every scenario, in run order. A row's `cfg` is its module's.
pub const ALL: &[Scenario] = &[
    scenario!("clock_monotonic", basics::clock_monotonic),
    scenario!("dma_alloc", basics::dma_alloc),
    scenario!("pci_enumerate", basics::pci_enumerate),
    #[cfg(target_arch = "x86_64")]
    scenario!(
        "pci_config_mechanisms_agree",
        basics::pci_config_mechanisms_agree
    ),
    scenario!("nvme_registers", basics::nvme_registers),
    #[cfg(target_arch = "aarch64")]
    scenario!("xhci_registers", basics::xhci_registers),
    #[cfg(target_arch = "x86_64")]
    scenario!("platform_registers", basics::platform_registers),
    #[cfg(all(feature = "pit", target_arch = "x86_64"))]
    scenario!(
        "pit_clockevent_and_calibration",
        pit::clockevent_and_calibration
    ),
    #[cfg(all(feature = "hpet", target_arch = "x86_64"))]
    scenario!("hpet_clockevent", hpet::clockevent),
    #[cfg(all(feature = "apic", target_arch = "x86_64"))]
    scenario!("apic_ioapic_timer_ipi_delivery", apic::delivery),
    #[cfg(all(feature = "rtc-cmos", target_arch = "x86_64"))]
    scenario!("rtc_cmos_clock_alarm_nvram", rtc_cmos::clock_alarm_nvram),
    #[cfg(all(feature = "i8042", target_arch = "x86_64"))]
    scenario!("i8042_keyboard_and_mouse", i8042::keyboard_and_mouse),
    #[cfg(all(feature = "ipmi", target_arch = "x86_64"))]
    scenario!("ipmi_device_id_kcs_and_bt", ipmi::device_id_kcs_and_bt),
    #[cfg(all(feature = "i2c-i801", target_arch = "x86_64"))]
    scenario!("i2c_i801_spd_eeprom", i2c_i801::spd_eeprom),
    #[cfg(all(feature = "tpm", target_arch = "x86_64"))]
    scenario!("tpm_startup_random_extend", tpm::startup_random_extend),
    #[cfg(all(feature = "uart8250", target_arch = "x86_64"))]
    scenario!("uart8250_loopback_roundtrip", uart8250::loopback_roundtrip),
    #[cfg(feature = "selftest-exception")]
    scenario!("selftest_exception", basics::selftest_exception),
    #[cfg(feature = "nvme")]
    scenario!("nvme_io_roundtrip", nvme::io_roundtrip),
    #[cfg(all(feature = "amd-iommu", target_arch = "x86_64"))]
    scenario!("amd_iommu_translate_nvme", amd_iommu::translate_nvme),
    #[cfg(all(feature = "intel-iommu", target_arch = "x86_64"))]
    scenario!("intel_iommu_translate_nvme", intel_iommu::translate_nvme),
    #[cfg(feature = "xhci")]
    scenario!("xhci_enumerate_device", xhci::enumerate_device),
    #[cfg(feature = "usb")]
    scenario!("usb_storage_and_keyboard", usb::storage_and_keyboard),
    #[cfg(feature = "usb-classes")]
    scenario!("usb_uas_streams", usb_classes::uas_streams),
    #[cfg(feature = "usb-classes")]
    scenario!("usb_audio_playback", usb_classes::audio_playback),
    #[cfg(feature = "ahci")]
    scenario!("ahci_ncq_roundtrip", ahci::ncq_roundtrip),
    #[cfg(feature = "e1000e")]
    scenario!("e1000e_arp_roundtrip", e1000e::arp_roundtrip),
    #[cfg(feature = "igb")]
    scenario!("igb_arp_roundtrip", igb::arp_roundtrip),
    #[cfg(feature = "hda")]
    scenario!("hda_playback", hda::playback),
    #[cfg(feature = "virtio")]
    scenario!("virtio_blk_roundtrip", virtio::blk_roundtrip),
    #[cfg(feature = "virtio")]
    scenario!("virtio_blk_packed_roundtrip", virtio::blk_packed_roundtrip),
    #[cfg(feature = "virtio")]
    scenario!("virtio_net_arp_roundtrip", virtio::net_arp_roundtrip),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_mmio_rng", virtio_extra::mmio_rng),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!(
        "virtio_mmio_blk_roundtrip",
        virtio_extra::mmio_blk_roundtrip
    ),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_rng_read", virtio_extra::rng_read),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_console_write", virtio_extra::console_write),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_scsi_roundtrip", virtio_extra::scsi_roundtrip),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_input_probe", virtio_extra::input_probe),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_balloon_inflate", virtio_extra::balloon_inflate),
    #[cfg(all(feature = "virtio", target_arch = "aarch64"))]
    scenario!("virtio_gpu_scanout", virtio_extra::gpu_scanout),
    #[cfg(all(feature = "arm-timer", target_arch = "aarch64"))]
    scenario!("arm_timer_oneshot", arm_timer::oneshot),
    #[cfg(all(feature = "pl031", target_arch = "aarch64"))]
    scenario!("pl031_rtc", pl031::rtc),
    #[cfg(all(feature = "pl011", target_arch = "aarch64"))]
    scenario!("pl011_loopback", pl011::loopback),
    #[cfg(all(feature = "gic", target_arch = "aarch64"))]
    scenario!("gic_timer_irq", gic::timer_irq),
    #[cfg(all(feature = "smmu-v3", target_arch = "aarch64"))]
    scenario!("smmu_v3_translate_nvme", smmu_v3::translate_nvme),
    #[cfg(feature = "pci")]
    scenario!("pci_port_services", pci::port_services),
    #[cfg(feature = "ufs")]
    scenario!("ufs_legacy_roundtrip", ufs::legacy_roundtrip),
    #[cfg(feature = "ufs")]
    scenario!("ufs_mcq_roundtrip", ufs::mcq_roundtrip),
    #[cfg(feature = "megaraid-sas")]
    scenario!("megaraid_sas_roundtrip", megaraid_sas::roundtrip),
    #[cfg(feature = "sdhci")]
    scenario!("sdhci_sd_roundtrip", sdhci::sd_roundtrip),
    #[cfg(all(feature = "bochs", target_arch = "aarch64"))]
    scenario!("bochs_display", bochs::display),
    #[cfg(all(feature = "bochs", target_arch = "x86_64"))]
    scenario!("bochs_vga_ports", bochs::vga_ports),
    #[cfg(feature = "concurrent")]
    scenario!("concurrent_bring_up", concurrent::bring_up),
];
