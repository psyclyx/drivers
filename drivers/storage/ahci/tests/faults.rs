//! Fault injection: task file errors on NCQ and non-NCQ commands and the
//! recovery decisions, interface and host bus errors leading to a hard
//! reset, device disconnect and hotplug, dropped completions and the
//! internal-command timeout escalation, link power management.

mod common;

use ahci::ctrl::Debounce;
use ahci::ctrl::{LpmDevice, LpmHints, LpmPolicy, Recovery};
use ahci::error::{Error, Fault as AhciFault, Wait};
use ahci::port::{Segment, Slot};
use ahci::regs::{PortCmd, PortIrq, SControl, port_base};
use ahci::wire::ata::{self, opcode};
use ahci::wire::{DeviceClass, Status};
use ahci_model::{DiskConfig, Fault, FaultRule, ModelConfig};
use common::*;
use sim::DmaBuffer;

fn rule(opcode: Option<u8>, tag: Option<u8>, fault: Fault) -> FaultRule {
    FaultRule {
        port: 0,
        opcode,
        tag,
        fault,
    }
}

#[test]
fn non_ncq_taskfile_error_is_a_device_error() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    sim.with_device(|m, _| {
        m.inject(rule(
            Some(opcode::READ),
            None,
            Fault::TaskfileError {
                status: 0x51,
                error: 0x40,
            },
        ));
    });
    let s = issue(&sim, &mut port, &ata::read_dma(0, 1, true).unwrap(), &seg);
    sim.advance(ms(1));
    // The HBA halted with PxCI still set: no completion, an error IRQ.
    assert!(port.completions(&sim).next().is_none());
    let irq = port.irq_status();
    assert!(irq.is_set(PortIrq::TFES) && irq.has_error() && !irq.needs_freeze());
    let snap = port.error_snapshot();
    assert_eq!(snap.ci, s.bit());
    let decision = Recovery::analyze(&snap, port.config().quirks);
    assert_eq!(
        decision,
        Recovery::DeviceError {
            slot: s,
            status: Status(0x51),
            error: ahci::wire::AtaError(0x40)
        }
    );
    assert!(matches!(decision, Recovery::DeviceError { error, .. } if error.is_media()));
    // Recover as Linux's EH would for a plain device error: stop/start the
    // engine, fail the command, carry on.
    let aborted = sim.run(port.stop_engine(&sim)).unwrap();
    assert_eq!(aborted, s.bit());
    port.start_engine();
    port.clear_serror(snap.serror);
    port.ack_irq(irq);
    assert!(port.is_idle());
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(0, 1, true).unwrap(),
        &seg,
    ));
}

#[test]
fn ncq_error_recovery_via_log_page_10h() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let mut bufs = Vec::new();
    for i in 0..8u32 {
        let mut b = alloc(&sim, 512);
        fill(&mut b, i);
        bufs.push(b);
    }
    // Tag 5 fails with ABRT; the device completes the others first in
    // real life, but the model halts the queue at the failure. Delay the
    // failing one so the earlier tags complete.
    sim.with_device(|m, _| {
        m.inject(rule(None, Some(5), Fault::Delay(ms(1))));
        m.inject(rule(
            None,
            Some(5),
            Fault::TaskfileError {
                status: 0x51,
                error: 0x04,
            },
        ));
    });
    let mut slots = Vec::new();
    for (i, b) in bufs.iter().enumerate() {
        slots.push(issue(
            &sim,
            &mut port,
            &ata::write_fpdma(2000 + i as u64, 1, false).unwrap(),
            &[Segment::new(b.bus_addr(), 512)],
        ));
    }
    let first = wait_completions(&sim, &mut port, 7, ms(5));
    // The non-faulted tags completed (the model batches what is due).
    assert!(first.iter().all(ahci::Completion::is_ok));
    assert!(!first.iter().any(|c| c.slot == Slot(5)));
    sim.advance(ms(2));
    let irq = port.irq_status();
    assert!(irq.is_set(PortIrq::TFES));
    let snap = port.error_snapshot();
    assert_eq!(
        Recovery::analyze(&snap, port.config().quirks),
        Recovery::NcqError
    );
    assert_eq!(snap.ncq_in_flight & (1 << 5), 1 << 5);
    let mut log = alloc(&sim, 512);
    let rec = sim.run(port.recover_ncq(&sim, &mut log)).expect("recover");
    assert_eq!(rec.failed, Slot(5));
    assert_eq!(rec.tf.status(), Status(0x51));
    assert!(rec.tf.error().is_aborted());
    assert_eq!(rec.tf.lba(), 2005);
    assert_eq!(rec.aborted & (1 << 5), 1 << 5);
    assert_eq!(rec.retry, rec.aborted & !(1 << 5));
    assert!(port.is_idle() && port.is_running());
    // The port works again and the device left its error state.
    let c = run_cmd(
        &sim,
        &mut port,
        &ata::write_fpdma(2005, 1, false).unwrap(),
        &[Segment::new(bufs[5].bus_addr(), 512)],
    );
    assert_ok(c);
    let written = read_all(&bufs[5]);
    sim.with_device(|m, _| {
        let d = m.disk(0).unwrap();
        assert!(d.ncq_error.is_none());
        assert_eq!(&d.data()[2005 * 512..2006 * 512], &written[..]);
    });
}

#[test]
fn interface_error_leads_to_hard_reset() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    sim.with_device(|m, _| m.inject(rule(None, None, Fault::InterfaceError)));
    let s = issue(&sim, &mut port, &ata::read_fpdma(0, 1).unwrap(), &seg);
    sim.advance(ms(1));
    let snap = port.error_snapshot();
    assert!(snap.irq.is_set(PortIrq::IFS) && snap.irq.needs_freeze());
    assert_eq!(
        Recovery::analyze(&snap, port.config().quirks),
        Recovery::Reset { hotplug: false }
    );
    // IGN_IRQ_IF_ERR boards ignore it.
    assert_eq!(
        Recovery::analyze(&snap, ahci::quirks::Quirks::IGN_IRQ_IF_ERR),
        Recovery::None
    );
    let out = sim
        .run(port.recover_reset(&sim, Debounce::Normal))
        .expect("reset");
    assert_eq!(out.class, DeviceClass::Ata);
    assert_eq!(out.aborted, s.bit());
    assert!(!port.is_frozen() && port.is_running() && port.is_idle());
    assert_eq!(port.serror().raw(), 0, "SError cleared by postreset");
    // The device forgot its configuration across the reset (as real
    // devices do): re-run configure before relying on NCQ features.
    sim.with_device(|m, _| assert!(!m.disk(0).unwrap().fpdma_aa));
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(0, 1, true).unwrap(),
        &seg,
    ));
}

#[test]
fn host_bus_error_resets_too() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    sim.with_device(|m, _| m.inject(rule(None, None, Fault::HostBusError)));
    issue(
        &sim,
        &mut port,
        &ata::read_dma(0, 1, true).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    sim.advance(ms(1));
    let snap = port.error_snapshot();
    assert_eq!(
        Recovery::analyze(&snap, port.config().quirks),
        Recovery::Reset { hotplug: false }
    );
    let out = sim.run(port.recover_reset(&sim, Debounce::Normal)).unwrap();
    assert_eq!(out.class, DeviceClass::Ata);
}

#[test]
fn device_disconnect_and_hotplug() {
    let (sim, ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    ctrl.enable_interrupts();
    let buf = alloc(&sim, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    // Pull the disk with a command in flight.
    sim.with_device(|m, _| m.inject(rule(None, None, Fault::Delay(ms(10)))));
    let s = issue(&sim, &mut port, &ata::read_dma(0, 1, true).unwrap(), &seg);
    sim.with_device(|m, _| m.disconnect(0));
    sim.advance(ms(1));
    assert!(sim.irq_asserted());
    let snap = port.error_snapshot();
    assert!(snap.irq.is_set(PortIrq::PRCS));
    assert!(!snap.sstatus.is_online());
    assert_eq!(
        Recovery::analyze(&snap, port.config().quirks),
        Recovery::LinkLost
    );
    assert!(port.completions(&sim).next().is_none());
    // Recover: the link stays offline, class None, the command is lost.
    let out = sim
        .run(port.recover_reset(&sim, Debounce::Hotplug))
        .expect("reset with no device is fine");
    assert_eq!(out.class, DeviceClass::None);
    assert_eq!(out.aborted, s.bit());
    assert!(!port.link_online());
    // Plug a different disk in: PhyRdy change, then probe it.
    sim.with_device(|m, _| {
        m.connect(
            0,
            DiskConfig {
                serial: "HOTPLUGGED000001",
                sectors: 4096,
                ..DiskConfig::default()
            },
        );
    });
    settle(&sim, ms(20));
    let snap = port.error_snapshot();
    assert!(snap.irq.is_set(PortIrq::PRCS));
    assert_eq!(
        Recovery::analyze(&snap, port.config().quirks),
        Recovery::Reset { hotplug: true }
    );
    let out = sim.run(port.recover_reset(&sim, Debounce::Normal)).unwrap();
    assert_eq!(out.class, DeviceClass::Ata);
    let mut idbuf = sim.alloc(512, 512);
    let id = sim.run(port.identify(&sim, &mut idbuf, out.class)).unwrap();
    assert_eq!(id.serial_str(), b"HOTPLUGGED000001");
    assert_eq!(id.sectors, 4096);
    let dev = sim.run(port.configure(&sim, &id, 0x8086)).unwrap();
    assert!(dev.ncq);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(0, 1, true).unwrap(),
        &seg,
    ));
}

#[test]
fn dropped_completion_times_out_with_escalation() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let mut buf = sim.alloc(512, 512);
    // Every IDENTIFY is dropped: three attempts with 20, 40, 80 ms.
    sim.with_device(|m, _| {
        for _ in 0..3 {
            m.inject(rule(Some(opcode::ID_ATA), None, Fault::Drop));
        }
    });
    let t0 = sim.now();
    let r = sim.run(port.identify(&sim, &mut buf, DeviceClass::Ata));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Command { opcode: 0xec },
                ..
            })
        ),
        "{r:?}"
    );
    let elapsed = sim.now() - t0;
    assert!(elapsed >= ms(140) && elapsed < ms(200), "{elapsed:?}");
    // Each attempt is one `Event::Waited`, not a driver log line.
    let timed_out = sim
        .events()
        .iter()
        .filter(|e| e.contains("wait Command timed out"))
        .count();
    assert_eq!(timed_out, 3, "{:?}", sim.events());
    // The port is usable afterwards (kick_engine restarted it).
    assert!(port.is_idle() && port.is_running());
    let id = sim
        .run(port.identify(&sim, &mut buf, DeviceClass::Ata))
        .unwrap();
    assert_eq!(id.sectors, 16384);
}

#[test]
fn dropped_data_path_command_is_aborted_by_stop_engine() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    sim.with_device(|m, _| m.inject(rule(None, None, Fault::Drop)));
    let s = issue(
        &sim,
        &mut port,
        &ata::read_fpdma(0, 1).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    let io_timeout = port.config().timeouts.io;
    assert_eq!(wait_completions(&sim, &mut port, 1, io_timeout), Vec::new());
    // The caller's io timer fires: stop_engine drops it (PxSACT cleared).
    let aborted = sim.run(port.stop_engine(&sim)).unwrap();
    assert_eq!(aborted, s.bit());
    assert_eq!(sim.mmio_read(port_base(0) + 0x34), 0);
    port.start_engine();
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_fpdma(0, 1).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    ));
}

#[test]
fn internal_command_device_error_is_reported_and_port_survives() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    // An unsupported SET FEATURES subcommand is aborted by the device.
    let r = sim.run(port.exec_internal(&sim, &ata::set_features(0x55, 0), &[], &[ms(20)]));
    assert!(matches!(
        r,
        Err(Error::Device(AhciFault::Command {
            opcode: 0xef,
            status: Status(0x51),
            error
        })) if error.is_aborted()
    ));
    assert!(port.is_idle() && port.is_running());
    assert_eq!(port.irq_status().raw(), 0, "error IRQ acknowledged");
    sim.run(port.flush(&sim, true)).unwrap();
}

#[test]
fn softreset_classifies_the_device() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    sim.clear_trace();
    let class = sim.run(port.softreset(&sim, ms(100))).expect("softreset");
    assert_eq!(class, DeviceClass::Ata);
    let t = sim.trace();
    // Two CI writes of bit 0 (the two SRST FISes), SRST set then cleared in
    // the command table.
    let ci = sim::trace::writes(&t, port_base(0) + 0x38);
    assert_eq!(ci.iter().filter(|(_, v)| *v == 1).count(), 2);
    assert!(port.is_idle());
    // The device forgot its settings.
    sim.with_device(|m, _| assert_eq!(m.disk(0).unwrap().xfer_mode, 0));
}

#[test]
fn lpm_policy_programs_registers_and_device() {
    let (sim, _ctrl, mut port, id, dev) = ready(ModelConfig::default());
    assert!(dev.lpm_ok && dev.dipm_ok);
    let ldev = LpmDevice {
        dipm: id.dipm,
        devslp: false,
        devslp_timing: ahci::ctrl::DevSlpTiming::default(),
    };
    let base = port_base(0);
    sim.run(port.set_lpm(
        &sim,
        LpmPolicy::MinPower,
        LpmHints {
            hipm: true,
            wake_only: false,
        },
        Some(&ldev),
    ))
    .unwrap();
    assert_eq!(port.lpm_policy(), LpmPolicy::MinPower);
    let cmd = PortCmd(sim.mmio_read(base + 0x18));
    assert!(cmd.is_set(PortCmd::ALPE) && cmd.is_set(PortCmd::ASP));
    let sctl = SControl(sim.mmio_read(base + 0x2c));
    assert_eq!(
        sctl.get(SControl::IPM),
        0x4,
        "partial and slumber allowed, devslp not"
    );
    assert_eq!(
        sim.mmio_read(base + 0x14) & (1 << 22),
        0,
        "PRCS masked under LPM"
    );
    sim.with_device(|m, _| assert!(m.disk(0).unwrap().dipm, "DIPM enabled on the device"));
    // Back to max power: ALPE/ASP cleared, IPM disallows everything, DIPM off.
    sim.run(port.set_lpm(&sim, LpmPolicy::MaxPower, LpmHints::default(), Some(&ldev)))
        .unwrap();
    let cmd = PortCmd(sim.mmio_read(base + 0x18));
    assert!(!cmd.is_set(PortCmd::ALPE) && !cmd.is_set(PortCmd::ASP));
    assert_eq!(SControl(sim.mmio_read(base + 0x2c)).get(SControl::IPM), 0x7);
    assert_ne!(sim.mmio_read(base + 0x14) & (1 << 22), 0);
    sim.with_device(|m, _| assert!(!m.disk(0).unwrap().dipm));
    // MedPower: partial only, no DIPM, no ALPE when hipm is not hinted.
    sim.run(port.set_lpm(&sim, LpmPolicy::MedPower, LpmHints::default(), Some(&ldev)))
        .unwrap();
    assert_eq!(SControl(sim.mmio_read(base + 0x2c)).get(SControl::IPM), 0x6);
    assert!(!PortCmd(sim.mmio_read(base + 0x18)).is_set(PortCmd::ALPE));
    // A reset forgets the policy.
    sim.run(port.reset_link(&sim, Debounce::Normal)).unwrap();
    assert_eq!(port.lpm_policy(), LpmPolicy::Unknown);
}

#[test]
fn devslp_timing_from_log_page() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(one_disk(DiskConfig {
        devslp: true,
        ..DiskConfig::default()
    }));
    let mut buf = sim.alloc(512, 512);
    let timing = sim
        .run(port.read_devslp_timing(&sim, &mut buf, true))
        .unwrap();
    assert!(timing.valid);
    assert_eq!((timing.mdat, timing.deto), (20, 30));
    // Without DevSlp support in the HBA the policy still applies.
    sim.run(port.set_lpm(
        &sim,
        LpmPolicy::MinPower,
        LpmHints {
            hipm: true,
            wake_only: false,
        },
        Some(&LpmDevice {
            dipm: false,
            devslp: true,
            devslp_timing: timing,
        }),
    ))
    .unwrap();
}

trait MmioRead {
    fn mmio_read(&self, off: usize) -> u32;
}
impl MmioRead for S {
    fn mmio_read(&self, off: usize) -> u32 {
        use hw::Mmio;
        self.mmio().read32(off)
    }
}

/// Surprise removal of the whole HBA with a command in flight (the
/// fault sweep in `tests/audit.rs` covers bring-up): no completion is
/// invented from all-ones `PxCI`, the interrupt status classifies as
/// `Recovery::Gone` rather than a port error, and recovery reports `Gone`.
#[test]
fn hba_vanishes_with_command_in_flight() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    sim.with_device(|m, _| m.inject(rule(None, None, Fault::Delay(ms(10)))));
    let _ = issue(&sim, &mut port, &ata::read_dma(0, 1, true).unwrap(), &seg);
    sim.with_device(|m, _| m.vanish());
    assert!(port.completions(&sim).next().is_none());
    let irq = port.irq_status();
    let snap = port.on_irq(irq).expect("all ones has error bits");
    assert_eq!(
        Recovery::analyze(&snap, port.config().quirks),
        Recovery::Gone
    );
    assert_eq!(
        sim.run(port.recover_reset(&sim, Debounce::Normal))
            .unwrap_err()
            .kind(),
        hw::Kind::Gone
    );
}
