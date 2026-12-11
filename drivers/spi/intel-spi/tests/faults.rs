//! Faults: write protection (the driver's refusal, the hardware's
//! `FCERR`/`AEL`), a cycle that never finishes, a cycle error, a removed
//! controller, and requests the driver refuses.

mod common;

use common::*;
use intel_spi::{Config, Error, Fault, Invalid, Wait};
use intel_spi_model::{BCR_BLE, ModelConfig, PrCfg};

fn ready(mcfg: ModelConfig, config: Config) -> (S, Spi) {
    let (sim, mut spi, pci) = world_with(mcfg, config);
    bring_up(&sim, &mut spi, &pci);
    (sim, spi)
}

#[test]
fn read_only_by_default() {
    let kind = ModelConfig::cnl().kind;
    let (sim, mut spi) = ready(ModelConfig::cnl(), Config::platform(kind));
    assert!(spi.detected().partition.unwrap().read_only);
    let e = sim.run(spi.write(&sim, BIOS, &[0])).unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::WriteProtected { addr: BIOS }));
    let e = sim.run(spi.erase(&sim, BIOS, 0x1000)).unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::WriteProtected { addr: BIOS }));
    assert_eq!(sim.with_device(|d, _| d.chip().stats().erases), 0);
}

#[test]
fn a_protected_range_is_refused_by_the_driver_or_the_hardware() {
    let mcfg = ModelConfig {
        prs: vec![PrCfg {
            base: 0xf00,
            limit: 0xfff,
            write: true,
            read: false,
        }],
        ..ModelConfig::cnl()
    };
    let (sim, mut spi) = ready(mcfg.clone(), cfg());
    let e = sim.run(spi.erase(&sim, BIOS, 0x1000)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::WriteProtected { .. })));
    // Told to ignore the protection status, the driver tries; the PR
    // still blocks inside its range (FCERR) and not outside it.
    let (sim, mut spi) = ready(
        mcfg,
        Config {
            ignore_protection_status: true,
            ..cfg()
        },
    );
    sim.run(spi.erase(&sim, BIOS, 0x1000))
        .expect("outside the range");
    let e = sim.run(spi.erase(&sim, 0xf0_0000, 0x1000)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(Fault::Cycle {
                addr: 0xf0_0000,
                ..
            })
        ),
        "{e:?}"
    );
}

#[test]
fn bios_lock_blocks_writes_in_hardware() {
    // Linux exposes a writable partition even when BCR.WPD would not
    // stick; the PCH then fails the cycle.
    let (sim, mut spi) = ready(
        ModelConfig {
            bcr: BCR_BLE,
            ..ModelConfig::cnl()
        },
        cfg(),
    );
    assert!(spi.detected().bios_locked);
    let e = sim.run(spi.erase(&sim, BIOS, 0x1000)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Cycle { .. })), "{e:?}");
}

#[test]
fn region_permissions_are_access_errors() {
    let (sim, mut spi) = ready(ModelConfig::cnl(), cfg());
    // The ME region: neither readable nor writable by the host.
    let mut b = [0u8; 16];
    let e = sim.run(spi.read(&sim, 0x2000, &mut b)).unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::Access { addr: 0x2000, .. })),
        "{e:?}"
    );
    let e = sim.run(spi.write(&sim, 0x2000, &[1])).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Access { .. })), "{e:?}");
    // The next cycle clears the stale status and works.
    sim.run(spi.read(&sim, BIOS, &mut b)).unwrap();
}

#[test]
fn a_stuck_cycle_times_out() {
    let (sim, mut spi) = ready(
        ModelConfig::cnl(),
        Config {
            timeouts: fast(),
            ..cfg()
        },
    );
    sim.with_device(|d, _| d.inject(intel_spi_model::Fault::StuckBusy));
    let mut b = [0u8; 4];
    let e = sim.run(spi.read(&sim, BIOS, &mut b)).unwrap_err();
    match e {
        Error::Timeout {
            waiting_for,
            timeout,
        } => {
            assert_eq!(waiting_for, Wait::HwCycle);
            assert_eq!(timeout.after, ms(5));
            assert!(timeout.last.is_some_and(|v| v & (1 << 5) != 0));
        }
        e => panic!("{e:?}"),
    }
    assert!(
        sim.events().iter().any(|e| e.contains("HwCycle")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn a_cycle_error_is_reported_once() {
    let (sim, mut spi) = ready(ModelConfig::cnl(), cfg());
    sim.with_device(|d, _| d.inject(intel_spi_model::Fault::CycleError));
    let mut b = [0u8; 4];
    let e = sim.run(spi.read(&sim, BIOS + 8, &mut b)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Cycle { addr, .. }) if addr == BIOS + 8));
    sim.run(spi.read(&sim, BIOS + 8, &mut b)).unwrap();
}

#[test]
fn a_removed_controller_is_gone() {
    let (sim, mut spi) = ready(ModelConfig::cnl(), cfg());
    sim.with_device(|d, _| d.vanish());
    let mut b = [0u8; 4];
    assert_eq!(sim.run(spi.read(&sim, BIOS, &mut b)), Err(Error::Gone));
    assert_eq!(sim.run(spi.write(&sim, BIOS, &[0])), Err(Error::Gone));
    assert_eq!(sim.run(spi.erase(&sim, BIOS, 0x1000)), Err(Error::Gone));
}

#[test]
fn requests_the_driver_refuses() {
    let (sim, mut spi) = ready(ModelConfig::cnl(), cfg());
    let mut b = [0u8; 4];
    let e = sim.run(spi.read(&sim, (16 << 20) - 2, &mut b)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::OutOfRange { .. })));
    let e = sim.run(spi.erase(&sim, BIOS + 0x800, 0x1000)).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::Erase(_))));
    // An operation outside the table.
    let op = intel_spi::MemOp::new(0x6b, 3, intel_spi::wire::Dir::In).data_width(4);
    let e = sim
        .run(spi.exec(&sim, op, 0, intel_spi::Data::In(&mut b)))
        .unwrap_err();
    assert_eq!(e, Error::Unsupported(intel_spi::Unsupported::Op(0x6b)));
    // A register read longer than the FIFO.
    let mut big = [0u8; 65];
    let op = intel_spi::MemOp::new(0x9f, 0, intel_spi::wire::Dir::In);
    let e = sim
        .run(spi.exec(&sim, op, 0, intel_spi::Data::In(&mut big)))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::Length(65)));
    // A data phase in the wrong direction.
    let e = sim
        .run(spi.exec(&sim, op, 0, intel_spi::Data::Out(&[1])))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::DataPhase));
}

#[test]
fn nothing_before_the_probes() {
    let (sim, mut spi, _) = world(ModelConfig::cnl());
    let mut b = [0u8; 4];
    assert_eq!(
        sim.run(spi.read(&sim, 0, &mut b)),
        Err(Error::Invalid(Invalid::NoFlash))
    );
    assert_eq!(
        sim.run(spi.erase(&sim, 0, 4096)),
        Err(Error::Invalid(Invalid::NoFlash))
    );
}
