//! Bring-up: BIOS handoff, halt, reset, register programming order, run.

mod common;

use core::time::Duration;

use common::Harness;
use hw::{DmaBuffer, Mmio};
use sim::Access;
use xhci::Error;
use xhci::ctrl::Handoff;
use xhci::quirks::Quirks;
use xhci::regs::{Usbcmd, Usbsts};
use xhci::wire::Command;
use xhci_model::ModelConfig;

#[test]
fn bios_handoff_released_by_bios() {
    let h = Harness::default();
    let sim = h.sim.clone();
    let outcome = sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap();
    assert_eq!(outcome, Handoff::Released);
    // The semaphore changed hands and SMIs are off.
    let legsup = h
        .ctrl
        .mmio()
        .read32(h.ctrl.port_map().legacy_offset.unwrap());
    assert_eq!(legsup & (1 << 16), 0, "BIOS owned still set");
    assert_ne!(legsup & (1 << 24), 0, "OS owned not set");
    assert!(h.ctrl.usbsts().is_set(Usbsts::HCH));
}

#[test]
fn bios_handoff_forced_when_bios_never_releases() {
    let cfg = ModelConfig {
        legacy: Some(None),
        ..ModelConfig::default()
    };
    let h = Harness::new(cfg, Quirks::NONE, 1, 256);
    let sim = h.sim.clone();
    let start = sim.now();
    let outcome = sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap();
    assert_eq!(outcome, Handoff::Forced);
    // Waited the full second before taking ownership.
    assert!(sim.now() - start >= Duration::from_secs(1));
    let legsup = h
        .ctrl
        .mmio()
        .read32(h.ctrl.port_map().legacy_offset.unwrap());
    assert_eq!(legsup & (1 << 16), 0);
}

#[test]
fn bios_handoff_without_legacy_cap() {
    let cfg = ModelConfig {
        legacy: None,
        ..ModelConfig::default()
    };
    let h = Harness::new(cfg, Quirks::NONE, 1, 256);
    let sim = h.sim.clone();
    assert_eq!(
        sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap(),
        Handoff::NoLegacyCap
    );
    assert!(h.ctrl.port_map().legacy_offset.is_none());
}

#[test]
fn probe_reads_capabilities_and_ports() {
    let h = Harness::default();
    let caps = h.ctrl.capabilities();
    assert_eq!(caps.max_slots(), 8);
    assert_eq!(caps.max_ports(), 4);
    assert_eq!(caps.hci_version, 0x110);
    assert_eq!(caps.max_scratchpad_buffers(), 2);
    assert!(caps.ac64());
    let (usb2, usb3) = h.ctrl.port_map().port_counts();
    assert_eq!((usb2, usb3), (2, 2));
    assert!(!h.ctrl.port_map().is_usb3(1));
    assert!(h.ctrl.port_map().is_usb3(3));
    // The USB 3 capability carries PSIs; port speed decodes through them.
    let cap = h.ctrl.port_map().protocol(3).unwrap();
    assert_eq!(cap.psic, 2);
    assert_eq!(cap.minor, 0x10);
    assert_eq!(cap.speed(4), xhci::regs::Speed::Super);
    assert_eq!(cap.speed(5), xhci::regs::Speed::SuperPlus);
    assert_eq!(
        h.ctrl.port_map().protocol(1).unwrap().speed(3),
        xhci::regs::Speed::High
    );
}

#[test]
fn reset_requires_halted() {
    let h = Harness::default();
    let sim = h.sim.clone();
    sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap();
    sim.run(h.ctrl.halt(&sim)).unwrap();
    sim.run(h.ctrl.reset(&sim)).unwrap();
    // Start it, then a reset must be refused.
    h.ctrl.program(&h.sim, &h.dcbaa, &h.cmd_ring);
    h.intr.program(&h.sim, false);
    sim.run(h.ctrl.run(&sim, &h.intr, 40_000)).unwrap();
    assert!(!h.ctrl.usbsts().is_set(Usbsts::HCH));
    assert_eq!(
        sim.run(h.ctrl.reset(&sim)),
        Err(Error::Invalid(xhci::Invalid::NotHalted))
    );
    sim.run(h.ctrl.halt(&sim)).unwrap();
    assert!(h.ctrl.usbsts().is_set(Usbsts::HCH));
}

/// The register write sequence of halt + reset + init + run matches the
/// order Linux emits in `xhci_gen_setup` -> `xhci_init` -> `xhci_run`.
#[test]
fn init_register_order_matches_linux() {
    let mut h = Harness::default();
    let sim = h.sim.clone();
    sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap();
    sim.clear_trace();
    sim.run(h.init_and_run()).unwrap();
    let op = h.ctrl.capabilities().op_base();
    let rt = h.ctrl.capabilities().rt_base();
    let writes: Vec<(usize, u64)> = sim
        .trace()
        .into_iter()
        .filter_map(|a| match a {
            Access::Write { offset, value, .. } => Some((offset, value)),
            _ => None,
        })
        .collect();
    let offsets: Vec<usize> = writes.iter().map(|w| w.0).collect();
    let expected = vec![
        op,        // USBCMD: clear RS|IRQS (xhci_quiesce/xhci_halt)
        op,        // USBCMD: HCRST (xhci_reset)
        op + 0x38, // CONFIG: MaxSlotsEn (xhci_enable_max_dev_slots)
        op + 0x18, // CRCR (xhci_set_cmd_ring_deq)
        op + 0x30, // DCBAAP
        op + 0x14, // DNCTRL (xhci_set_dev_notifications)
        rt + 0x28, // ERSTSZ (xhci_add_interrupter)
        rt + 0x30, // ERSTBA
        rt + 0x38, // ERDP (xhci_set_hc_event_deq)
        rt + 0x24, // IMOD (xhci_set_interrupter_moderation)
        op,        // USBCMD: INTE (xhci_run_finished)
        rt + 0x20, // IMAN: IE (xhci_enable_interrupter)
        op,        // USBCMD: RS (xhci_start)
    ];
    assert_eq!(offsets, expected, "trace: {:#?}", sim.trace());
    // Values: halt clears RS and the IRQ enables; reset sets HCRST.
    assert_eq!(writes[0].1 as u32 & (Usbcmd::IRQS | 1), 0);
    assert_ne!(writes[1].1 as u32 & 2, 0);
    assert_eq!(writes[2].1 & 0xff, 8);
    assert_eq!(writes[3].1 & 1, 1, "CRCR.RCS");
    assert_eq!(writes[3].1 & !0x3f, h.cmd_ring.ring().buffer().bus_addr().0);
    assert_eq!(writes[4].1, h.dcbaa.bus_addr().0);
    assert_eq!(writes[5].1 & 0xffff, 1 << 1, "DNCTRL FWAKE");
    assert_eq!(writes[6].1, 2, "ERSTSZ");
    assert_eq!(writes[9].1 & 0xffff, 160, "IMOD 40 us / 250 ns");
    assert!(h.ctrl.usbcmd().is_set(Usbcmd::RS));
    assert!(!h.ctrl.usbsts().is_set(Usbsts::HCH));
    assert!(h.sim.with_device(|m, _| m.is_running()));
}

#[test]
fn noop_command_round_trip_and_interrupt() {
    let mut h = Harness::default();
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    let ev = sim.run(h.command(Command::NoOp)).unwrap();
    assert!(ev.code.is_success());
    assert_eq!(ev.trb_pointer, h.cmd_ring.ring().buffer().bus_addr().0);
    assert_eq!(h.cmd_ring.outstanding(), 0);
    assert!(h.mailbox.irqs >= 1, "the completion raised an interrupt");
    // EINT and IP were acknowledged, EHB cleared.
    assert!(!h.ctrl.usbsts().is_set(Usbsts::EINT));
    assert!(!sim.irq_asserted());
    // Twenty more to wrap the 16-entry event ring segments.
    for _ in 0..40 {
        sim.run(h.command(Command::NoOp)).unwrap();
    }
    assert!(h.intr.ring().dequeue() < 32);
}

#[test]
fn zero_64b_regs_quirk_path() {
    let h = Harness::new(ModelConfig::default(), Quirks::ZERO_64B_REGS, 1, 256);
    let sim = h.sim.clone();
    sim.run(h.ctrl.bios_handoff(&sim, false)).unwrap();
    sim.run(h.ctrl.halt(&sim)).unwrap();
    // Harmless on a controller with zero upper halves.
    sim.run(h.ctrl.zero_64b_regs(&sim));
    sim.run(h.ctrl.reset(&sim)).unwrap();
}

#[test]
fn stop_resets_to_default_on_quirk() {
    let mut h = Harness::new(ModelConfig::default(), Quirks::RESET_TO_DEFAULT, 1, 256);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    sim.run(h.ctrl.stop(&sim, &h.intr, false)).unwrap();
    assert!(h.ctrl.usbsts().is_set(Usbsts::HCH));
    assert!(
        h.sim.with_device(|m, _| m
            .records
            .iter()
            .filter(|r| matches!(r, xhci_model::Record::Reset))
            .count())
            >= 2
    );
}

#[test]
fn for_pci_reads_id_and_revision_from_the_key() {
    use hw::{PciId, PciKey};
    use sim::pci::ConfigBytes;
    use xhci::ctrl::Config;
    // QEMU's qemu-xhci: no PCI quirks; HCIVERSION 1.0 is detected.
    let qemu = ConfigBytes::new()
        .with_id(PciId::new(0x1b36, 0x000d))
        .with_revision(1);
    let cfg = Config::for_pci(PciKey::read_from(&qemu), 0x100).unwrap();
    assert_eq!(cfg.quirks, xhci::Quirks::NONE);
    // Intel Panther Point: the id-keyed quirks come through the key.
    let pp = ConfigBytes::new()
        .with_id(PciId::new(0x8086, 0x1e31))
        .with_revision(4);
    let cfg = Config::for_pci(PciKey::read_from(&pp), 0x100).unwrap();
    assert!(
        cfg.quirks
            .contains(xhci::Quirks::EP_LIMIT_QUIRK | xhci::Quirks::INTEL_HOST)
    );
    assert_eq!(
        cfg.quirks,
        xhci::quirks_for(
            PciKey::new(PciId::new(0x8086, 0x1e31)).with_revision(4),
            0x100
        )
    );
}
