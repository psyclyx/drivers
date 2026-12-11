//! Bring-up scenarios: BIOS/OS handoff, HBA reset and register ordering,
//! port initialisation, COMRESET and signature, IDENTIFY, quirk
//! application, and the ways the HBA or device can fail to come up.

mod common;

use ahci::ctrl::Debounce;
use ahci::ctrl::{Config, DeviceConfig, Handoff, Timeouts};
use ahci::error::{Error, Fault, Invalid, Unsupported, Wait};
use ahci::quirks::{self, Quirks};
use ahci::regs::{self, Cap, PortCmd, port_base};
use ahci::wire::DeviceClass;
use ahci::wire::ata::xfer;
use ahci_model::{DiskConfig, ModelConfig};
use common::*;
use core::time::Duration;

#[test]
fn controller_new_reads_and_fixes_up_caps() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.port_map(), 0x3f);
    assert_eq!(ctrl.nr_ports(), 6);
    assert_eq!(ctrl.nr_cmd_slots(), 32);
    assert!(ctrl.dma_64bit());
    assert_eq!(ctrl.version(), regs::version(1, 0x300));
    assert!(ctrl.cap().is_set(Cap::SNCQ));
    assert_eq!(ctrl.quirks(), Quirks::INTEL_PCS_QUIRK);
    assert_eq!(ctrl.ports().collect::<Vec<_>>(), [0, 1, 2, 3, 4, 5]);
    // new() changes nothing: no writes in the trace.
    assert!(
        no_writes(&sim.trace()),
        "Controller::new wrote to the device"
    );
    assert!(matches!(
        ctrl.port_config(6),
        Err(Invalid::PortNotImplemented(6))
    ));
    let pc = ctrl.port_config(0).unwrap();
    assert!(pc.s64a && pc.ncq && pc.clo && pc.alpm && !pc.sss);
    assert_eq!(pc.layout.slots, 32);
    assert_eq!(pc.layout.prdt_entries, 168);
}

#[test]
fn quirks_override_caps_and_port_map() {
    // NO_NCQ and 32BIT_ONLY turn capabilities off (ahci_save_initial_config).
    let cfg = Config {
        timeouts: fast(),
        ..Config::new(Quirks::NO_NCQ | Quirks::BIT32_ONLY | Quirks::NO_SNTF)
    };
    let (_sim, ctrl) = world_with(ModelConfig::default(), cfg);
    assert!(!ctrl.cap().is_set(Cap::SNCQ));
    assert!(!ctrl.cap().is_set(Cap::S64A));
    assert!(!ctrl.cap().is_set(Cap::SSNTF));
    assert!(!ctrl.port_config(0).unwrap().ncq);
    assert!(!ctrl.port_config(0).unwrap().s64a);
    // YES_NCQ turns it on even if the HBA says no.
    let model = ModelConfig {
        ncq: false,
        ..ModelConfig::default()
    };
    let (_sim, ctrl) = world_with(
        model.clone(),
        Config {
            timeouts: fast(),
            ..Config::new(Quirks::YES_NCQ)
        },
    );
    assert!(ctrl.cap().is_set(Cap::SNCQ));
    let (_sim, ctrl) = world_with(model, Config::new(Quirks::NONE));
    assert!(!ctrl.cap().is_set(Cap::SNCQ));
    // mask_port_map restricts, force_port_map replaces.
    let (_sim, ctrl) = world_with(
        ModelConfig::default(),
        Config {
            mask_port_map: 0x5,
            ..Config::new(Quirks::NONE)
        },
    );
    assert_eq!(ctrl.port_map(), 0x5);
    assert_eq!(ctrl.ports().collect::<Vec<_>>(), [0, 2]);
    assert!(!ctrl.has_port(1));
    let (_sim, ctrl) = world_with(
        ModelConfig::default(),
        Config {
            force_port_map: 0x1,
            ..Config::new(Quirks::NONE)
        },
    );
    assert_eq!(ctrl.port_map(), 0x1);
    // PI = 0 on an AHCI 1.2 HBA: fabricated from CAP.NP.
    let (_sim, ctrl) = world_with(
        ModelConfig {
            port_map: Some(0),
            version: regs::version(1, 0x200),
            ports: 4,
            ..ModelConfig::default()
        },
        Config::new(Quirks::NONE),
    );
    assert_eq!(ctrl.port_map(), 0xf);
    // More PI bits than CAP.NP + 1: PI is distrusted; on 1.3 that leaves
    // no ports.
    let (_sim, ctrl) = world_with(
        ModelConfig {
            port_map: Some(0xff),
            ports: 4,
            ..ModelConfig::default()
        },
        Config::new(Quirks::NONE),
    );
    assert_eq!(ctrl.port_map(), 0);
    assert_eq!(ctrl.nr_ports(), 4);
}

#[test]
fn hba_reset_sequence_and_restore() {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.clear_trace();
    sim.run(ctrl.reset(&sim)).expect("reset");
    let t = sim.trace();
    let ae = find_write(&t, 0x04, |v| v & (1 << 31) != 0).expect("AE set");
    let hr = find_write(&t, 0x04, |v| v & 1 != 0).expect("HR set");
    assert!(ae < hr, "AHCI mode enabled before reset");
    // After the reset: CAP, PI written back, every port's PxCMD cap bits.
    let cap_w = find_write(&t, 0x00, |_| true).expect("CAP restored");
    let pi_w = find_write(&t, 0x0c, |v| v == 0x3f).expect("PI restored");
    assert!(hr < cap_w && cap_w < pi_w);
    for n in 0..6 {
        assert!(find_write(&t, port_base(n) + 0x18, |_| true).is_some());
    }
    assert!(ahci::regs::Ghc(sim.mmio_read(0x04)).is_set(ahci::regs::Ghc::AE));
    // Elapsed: one reset latency plus polls, well under the 50 ms budget.
    assert!(sim.now().as_nanos() < 20_000_000);
    // NO_WRITE_TO_RO skips the restore.
    let (sim, ctrl) = world_with(
        ModelConfig::default(),
        Config {
            timeouts: fast(),
            ..Config::new(Quirks::NO_WRITE_TO_RO)
        },
    );
    sim.clear_trace();
    sim.run(ctrl.reset(&sim)).expect("reset");
    assert!(find_write(&sim.trace(), 0x0c, |_| true).is_none());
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

#[test]
fn hba_reset_timeout_and_gone() {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.set_hba_reset_hangs(true));
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::HbaReset,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now().as_nanos() >= 50_000_000);
    // A vanished HBA fails fast at attach.
    let (sim, _ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    let r = ahci::ctrl::Controller::new(sim.mmio(), config());
    assert!(matches!(r, Err(Error::Gone)));
}

#[test]
fn ahci_enable_retries_on_sam_hba() {
    // CAP.SAM: AE is read-only 1; enable_ahci is a no-op.
    let (sim, ctrl) = world(ModelConfig {
        sam: true,
        ..ModelConfig::default()
    });
    assert!(ctrl.cap().is_set(Cap::SAM));
    sim.clear_trace();
    sim.run(ctrl.enable_ahci(&sim)).unwrap();
    assert!(find_write(&sim.trace(), 0x04, |_| true).is_none());
}

#[test]
fn bios_handoff_variants() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(sim.run(ctrl.bios_handoff(&sim)), Ok(Handoff::NotSupported));
    let (sim, ctrl) = world(ModelConfig {
        boh: true,
        ..ModelConfig::default()
    });
    assert_eq!(sim.run(ctrl.bios_handoff(&sim)), Ok(Handoff::AlreadyOwned));
    let (sim, ctrl) = world(ModelConfig {
        boh: true,
        bios_owned: true,
        bios_release_latency: ms(2),
        ..ModelConfig::default()
    });
    assert_eq!(sim.run(ctrl.bios_handoff(&sim)), Ok(Handoff::Released));
    // OOC acknowledged
    assert_eq!(sim.mmio_read(0x28) & (1 << 3), 0);
    let (sim, ctrl) = world(ModelConfig {
        boh: true,
        bios_owned: true,
        bios_busy: true,
        bios_release_latency: ms(20),
        ..ModelConfig::default()
    });
    assert_eq!(
        sim.run(ctrl.bios_handoff(&sim)),
        Ok(Handoff::ReleasedAfterBusy)
    );
    // BIOS never releases and is not busy: failure after 5 ms.
    let (sim, ctrl) = world(ModelConfig {
        boh: true,
        bios_owned: true,
        bios_release_latency: Duration::from_secs(10),
        ..ModelConfig::default()
    });
    assert!(matches!(
        sim.run(ctrl.bios_handoff(&sim)),
        Err(Error::Device(Fault::Handoff { .. }))
    ));
}

#[test]
fn port_init_order_matches_linux() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    sim.clear_trace();
    let port = make_port(&sim, &ctrl, 0);
    let t = sim.trace();
    let base = port_base(0);
    // ahci_port_init: the engine is already idle after the HBA reset, so
    // ahci_stop_engine() writes nothing ("check if the HBA is idle"); FRE
    // cleared, SERR cleared, PxIS cleared, IS bit.
    let fre_off = find_write(&t, base + 0x18, |v| v & (1 << 4) == 0).expect("FRE off");
    let serr = find_write(&t, base + 0x30, |_| true).expect("SERR cleared");
    let is_bit = find_write(&t, 0x08, |v| v == 1).expect("IS bit cleared");
    assert!(fre_off < serr && serr < is_bit);
    // ahci_port_resume: CLB/FB programmed, then FRE, then ST.
    let clb = find_write(&t, base, |v| v == port.cmd_list_addr().0 & 0xffff_ffff).expect("CLB");
    let clbu = find_write(&t, base + 0x04, |_| true).expect("CLBU");
    let fb = find_write(&t, base + 0x08, |v| v == port.rx_fis_addr().0 & 0xffff_ffff).expect("FB");
    let fre_on = find_write_from(&t, fb + 1, base + 0x18, |v| v & (1 << 4) != 0).expect("FRE on");
    let st_on = find_write_from(&t, fre_on + 1, base + 0x18, |v| v & 1 != 0).expect("ST on");
    assert!(is_bit < clbu && clbu < clb && clb < fb && fb < fre_on && fre_on < st_on);
    let cmd = PortCmd(sim.mmio_read(base + 0x18));
    assert!(cmd.is_set(PortCmd::ST) && cmd.is_set(PortCmd::FRE));
    assert!(cmd.is_set(PortCmd::CR) && cmd.is_set(PortCmd::FR));
    assert!(!cmd.is_set(PortCmd::PMA));
    assert!(port.is_running() && port.is_frozen());
    // PxIE untouched while frozen; thaw programs DEF_PORT_IRQ.
    assert_eq!(sim.mmio_read(base + 0x14), 0);
}

#[test]
fn comreset_signature_identify_configure() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 0);
    sim.clear_trace();
    let class = sim
        .run(port.reset_link(&sim, Debounce::Normal))
        .expect("reset");
    assert_eq!(class, DeviceClass::Ata);
    let t = sim.trace();
    let base = port_base(0);
    // COMRESET: SCTL.DET=1 then DET=0, engine stopped before and started after.
    let det1 = find_write(&t, base + 0x2c, |v| v & 0xf == 1).expect("DET=1");
    let det0 =
        find_write_from(&t, det1 + 1, base + 0x2c, |v| v.trailing_zeros() >= 4).expect("DET=0");
    let st_off = find_write(&t, base + 0x18, |v| v & 1 == 0).expect("engine stop");
    assert!(st_off < det1 && det1 < det0);
    assert!(
        find_write_from(&t, det0 + 1, base + 0x18, |v| v & 1 != 0).is_some(),
        "engine restarted after reset"
    );
    assert!(port.link_online());
    assert_eq!(port.signature(), 0x0000_0101);
    assert!(!port.is_frozen(), "thawed after a successful reset");
    // DEF_PORT_IRQ minus PORT_IRQ_BAD_PMP (ahci_pmp_detach()).
    assert_eq!(
        sim.mmio_read(base + 0x14),
        ahci::regs::PortIrq::DEFAULT.raw() & !(1 << 23)
    );

    let mut buf = sim.alloc(512, 512);
    let id = sim
        .run(port.identify(&sim, &mut buf, class))
        .expect("identify");
    assert_eq!(id.model_str(), b"PURE AHCI MODEL DISK");
    assert_eq!(id.serial_str(), b"PUREAHCI0000001");
    assert_eq!(id.firmware_str(), b"1.0");
    assert_eq!(id.sectors, 16384);
    assert_eq!(id.logical_sector_size, 512);
    assert!(id.lba48 && id.ncq && id.trim && id.fua && id.flush_ext);
    assert_eq!(id.queue_depth, 32);
    assert_eq!(id.sata_gen, 3);
    assert!(id.is_sata);

    let dev: DeviceConfig = sim
        .run(port.configure(&sim, &id, quirks::vendor::INTEL))
        .expect("configure");
    assert!(dev.ncq && dev.fua && dev.lba48 && dev.trim);
    assert_eq!(dev.queue_depth, 32);
    assert_eq!(dev.max_sectors, 65535);
    assert!(!dev.flush_ext, "FLUSH EXT only above 2^28 sectors");
    assert!(dev.fpdma_aa);
    assert_eq!(dev.xfer_mode, xfer::UDMA_6);
    assert!(dev.lpm_ok && dev.dipm_ok);
    sim.with_device(|m, _| {
        let d = m.disk(0).unwrap();
        assert_eq!(
            d.xfer_mode,
            xfer::UDMA_6,
            "SET FEATURES xfer reached the device"
        );
        assert!(d.fpdma_aa);
    });
    assert!(port.is_idle());
}

#[test]
fn empty_port_reports_no_device() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 1);
    let class = sim
        .run(port.reset_link(&sim, Debounce::Normal))
        .expect("reset");
    assert_eq!(class, DeviceClass::None);
    assert!(!port.link_online());
    let mut buf = sim.alloc(512, 512);
    assert!(matches!(
        sim.run(port.identify(&sim, &mut buf, class)),
        Err(Error::Unsupported(Unsupported::Class(DeviceClass::None)))
    ));
}

#[test]
fn never_ready_device_exhausts_reset_deadlines() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 0);
    sim.with_device(|m, _| m.set_never_ready(0, true));
    let t0 = sim.now();
    let r = sim.run(port.reset_link(&sim, Debounce::Normal));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::DeviceReady,
                ..
            })
        ),
        "{r:?}"
    );
    // Four attempts: 60 + 60 + 120 + 30 ms of budget plus cool-downs.
    let elapsed = sim.now() - t0;
    assert!(elapsed >= ms(270), "{elapsed:?}");
    assert!(elapsed < ms(400), "{elapsed:?}");
    assert!(port.is_frozen());
    assert!(
        port.is_running(),
        "engine restarted even after a failed reset"
    );
}

#[test]
fn slow_spinup_is_covered_by_a_later_deadline() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 0);
    // Signature arrives 100 ms after link-up: beyond the first two 60 ms
    // budgets, inside the third (120 ms).
    sim.with_device(|m, _| m.set_spinup(0, ms(100)));
    let class = sim
        .run(port.reset_link(&sim, Debounce::Normal))
        .expect("reset");
    assert_eq!(class, DeviceClass::Ata);
    let warns = sim
        .logs()
        .iter()
        .filter(|(_, m)| m.contains("retrying"))
        .count();
    assert_eq!(warns, 2);
}

#[test]
fn staggered_spinup_sets_sud() {
    let (sim, ctrl) = world(ModelConfig {
        sss: true,
        ..ModelConfig::default()
    });
    bring_up(&sim, &ctrl);
    assert!(ctrl.cap().is_set(Cap::SSS));
    // Before SUD the device is not detected.
    assert_eq!(sim.mmio_read(port_base(0) + 0x28) & 0xf, 0);
    let mut port = make_port(&sim, &ctrl, 0);
    assert!(PortCmd(sim.mmio_read(port_base(0) + 0x18)).is_set(PortCmd::SUD));
    let (class, id, _) = probe(&sim, &mut port);
    assert_eq!(class, DeviceClass::Ata);
    assert_eq!(id.sectors, 16384);
}

#[test]
fn puis_drive_is_spun_up_and_reidentified() {
    let (sim, _ctrl, _port, id, _dev) = ready(one_disk(DiskConfig {
        puis: true,
        ..DiskConfig::default()
    }));
    assert_eq!(id.sectors, 16384);
    sim.with_device(|m, _| {
        let ex = &m.disk(0).unwrap().executed;
        let spin = ex
            .iter()
            .position(|t| t.command == 0xef && t.feature == 0x07)
            .expect("SET FEATURES spin-up issued");
        let ids: Vec<usize> = ex
            .iter()
            .enumerate()
            .filter(|(_, t)| t.command == 0xec)
            .map(|(i, _)| i)
            .collect();
        assert!(ids.len() >= 2 && ids[0] < spin && spin < ids[1]);
    });
}

#[test]
fn device_quirks_shape_configuration() {
    // A model in the quirk table: Samsung 860 gets NO_NCQ_TRIM etc.; a
    // NONCQ firmware disables NCQ; NO_FUA disables FUA.
    let (sim, _ctrl, _port, _id, dev) = ready(one_disk(DiskConfig {
        model: "ST31500341AS",
        firmware: "SD17",
        ..DiskConfig::default()
    }));
    assert!(dev.quirks.contains(ahci::quirks::DevQuirks::NONCQ));
    assert!(!dev.ncq);
    assert_eq!(dev.queue_depth, 1);
    assert!(!dev.fua, "FUA needs NCQ");
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m.contains("firmware update"))
    );
    // (Rows whose firmware glob is longer than the 8-byte IDENTIFY field,
    // such as "WDC WD2500JD-00HBB0" / "WD-WMAL71490727", can never match;
    // Linux has the same dead rows.)
    let (_sim, _ctrl, _port, _id, dev) = ready(one_disk(DiskConfig {
        model: "HDS724040KLSA80",
        firmware: "KFAOA20N",
        ..DiskConfig::default()
    }));
    assert!(dev.quirks.contains(ahci::quirks::DevQuirks::BROKEN_HPA));
    let (_sim, _ctrl, _port, _id, dev) = ready(one_disk(DiskConfig {
        model: "Samsung SSD 860 EVO 1TB",
        firmware: "RVT04B6Q",
        ..DiskConfig::default()
    }));
    assert!(dev.quirks.contains(ahci::quirks::DevQuirks::NO_NCQ_TRIM));
    assert!(dev.ncq, "NCQ itself is fine on Intel");
    assert!(dev.lpm_ok, "NO_LPM_ON_ATI_AND_AMD does not apply to Intel");
    // "Config  Disk" is disabled outright.
    let (sim, ctrl) = world(one_disk(DiskConfig {
        model: "Config  Disk",
        ..DiskConfig::default()
    }));
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 0);
    let class = sim.run(port.reset_link(&sim, Debounce::Normal)).unwrap();
    let mut buf = sim.alloc(512, 512);
    let id = sim.run(port.identify(&sim, &mut buf, class)).unwrap();
    assert!(matches!(
        sim.run(port.configure(&sim, &id, quirks::vendor::INTEL)),
        Err(Error::Unsupported(Unsupported::Class(DeviceClass::Ata)))
    ));
}

#[test]
fn hba_quirks_reach_the_device_configuration() {
    // SECT255 caps max_sectors; NO_FPDMA_AA skips the AA enable.
    let cfg = Config {
        timeouts: fast(),
        ..Config::new(Quirks::SECT255 | Quirks::NO_FPDMA_AA)
    };
    let (sim, ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 0);
    let (_, _, dev) = probe(&sim, &mut port);
    assert_eq!(dev.max_sectors, 255);
    assert!(!dev.fpdma_aa);
    sim.with_device(|m, _| assert!(!m.disk(0).unwrap().fpdma_aa));
}

#[test]
fn timeouts_default_to_linux() {
    let cfg = Config::new(Quirks::NONE);
    assert_eq!(cfg.timeouts, Timeouts::LINUX);
    assert_eq!(cfg.timeouts.hba_reset.limit, Duration::from_secs(1));
}

/// The control futures are `Send` when the caller's types are (D5.4), and
/// their sizes are what an embedder pinning them in a static needs (the
/// README records them).
#[test]
fn control_futures_are_send() {
    use ahci::port::Port;
    use hw::dma::HostDma;
    use hw::testing::assert_send;
    use hw::{Mmio, NopHal};
    /// A `Sync` ABAR (as `hal-baremetal::VolatileMmio` is; `ArrayMmio` is
    /// not, and a future holding `&M` across a sleep is `Send` only if `M:
    /// Sync`): one port, 32 slots, AHCI 1.3, everything else zero.
    #[derive(Clone, Copy)]
    struct Abar;
    impl Mmio for Abar {
        fn read32(&self, off: usize) -> u32 {
            match off {
                o if o == regs::HOST_CAP.offset => Cap(0).with(Cap::NCS, 31).raw(),
                o if o == regs::HOST_PORTS_IMPL.offset => 1,
                o if o == regs::HOST_VERSION.offset => regs::version(1, 0x300),
                _ => 0,
            }
        }
        fn write32(&self, _: usize, _: u32) {}
        fn read16(&self, _: usize) -> u16 {
            0
        }
        fn write16(&self, _: usize, _: u16) {}
        fn read8(&self, _: usize) -> u8 {
            0
        }
        fn write8(&self, _: usize, _: u8) {}
    }
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::<Abar, D>::new();
    let ctrl = ahci::Controller::new(Abar, config()).unwrap();
    let pc = ctrl.port_config(0).unwrap();
    let l = pc.layout;
    let buf = |n: usize| HostDma::new(vec![0; n], sim::BusAddr(0x10_0000));
    let mut port: Port<Abar, D> = Port::new(
        pc,
        Abar,
        buf(l.cmd_list_bytes()),
        buf(256),
        buf(l.cmd_tables_bytes()),
    )
    .unwrap();
    let mut id = buf(512);
    let mut sizes = Vec::new();
    {
        let f = ctrl.reset(&hal);
        assert_send(&f);
        sizes.push(("Controller::reset", size_of_val(&f)));
    }
    {
        let f = port.init(&hal);
        assert_send(&f);
        sizes.push(("Port::init", size_of_val(&f)));
    }
    {
        let f = port.reset_link(&hal, Debounce::Normal);
        assert_send(&f);
        sizes.push(("Port::reset_link", size_of_val(&f)));
    }
    {
        let f = port.identify(&hal, &mut id, DeviceClass::Ata);
        assert_send(&f);
        sizes.push(("Port::identify", size_of_val(&f)));
    }
    {
        let f = port.recover_ncq(&hal, &mut id);
        assert_send(&f);
        sizes.push(("Port::recover_ncq", size_of_val(&f)));
    }
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 4096, "{name} future is {size} bytes");
    }
}
