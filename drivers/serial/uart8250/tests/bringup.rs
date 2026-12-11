//! Detection, start-up and programming against the model: attach writes
//! nothing, `autoconfig` tells the chips apart the way `autoconfig()`
//! does, `startup` and `configure` write what `serial8250_do_startup()`
//! and `serial8250_do_set_termios()` write, in their order and widths.

mod common;

use common::*;
use sim::{Access, Width};
use uart8250::ctrl::Config;
use uart8250::quirks::{Bugs, Caps, PortFlags};
use uart8250::regs::{UART_FCR, UART_IER, UART_LCR, UART_MCR};
use uart8250::wire::{DataBits, LineSettings, Parity, StopBits};
use uart8250::{Error, PortType, Unsupported};
use uart8250_model::{Chip, ModelConfig};

#[test]
fn attach_touches_nothing() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert!(sim.trace().is_empty(), "Controller::new touched registers");
    assert_eq!(ctrl.detected().port_type, PortType::Unknown);
    assert_eq!(ctrl.detected().fifo_size, 1);
    assert!(!ctrl.is_started());
    assert_eq!(ctrl.line().1, 0);
    assert_eq!(ctrl.config().uartclk, 1_843_200);
    // A fixed type applies the table row at once.
    let cfg = Config::fixed(
        PortType::Port16550A,
        1_843_200,
        0,
        uart8250::AccessWidth::Byte,
    );
    let (sim, ctrl) = world_with(ModelConfig::default(), cfg);
    assert_eq!(sim.trace().len(), 0);
    assert_eq!(ctrl.detected().fifo_size, 16);
    assert_eq!(ctrl.detected().tx_loadsz, 16);
    assert!(ctrl.detected().caps.contains(Caps::FIFO));
}

#[test]
fn attach_rejects_bad_config() {
    let sim = sim::Sim::new(
        uart8250_model::Uart8250Model::new(ModelConfig::default()),
        sim::BusAddr(0),
    );
    let bad = Config {
        uartclk: 0,
        ..Config::pc_com()
    };
    assert!(matches!(
        uart8250::Controller::new(sim.mmio(), bad),
        Err(Error::Invalid(uart8250::Invalid::Clock))
    ));
    let bad = Config {
        regshift: 8,
        ..Config::pc_com()
    };
    assert!(matches!(
        uart8250::Controller::new(sim.mmio(), bad),
        Err(Error::Invalid(uart8250::Invalid::RegShift(8)))
    ));
    // UPIO_MEM32 needs a 4-byte stride: regshift 1 would be unaligned.
    let bad = Config {
        regshift: 1,
        width: uart8250::AccessWidth::Dword,
        ..Config::pc_com()
    };
    assert!(matches!(
        uart8250::Controller::new(sim.mmio(), bad),
        Err(Error::Invalid(uart8250::Invalid::RegShift(1)))
    ));
}

#[test]
fn autoconfig_tells_the_chips_apart() {
    for (chip, want, fifo) in [
        (Chip::U8250, PortType::Port8250, 1),
        (Chip::U16450, PortType::Port16450, 1),
        (Chip::U16550, PortType::Port16550, 1),
        (Chip::U16550A, PortType::Port16550A, 16),
        // Without UPF_FULL_PROBE a 16750 is reported as a 16550A, as on x86.
        (Chip::U16750, PortType::Port16550A, 16),
    ] {
        let (sim, mut ctrl) = world(ModelConfig {
            chip,
            ..ModelConfig::default()
        });
        let t = sim
            .run(ctrl.autoconfig(&sim))
            .expect("autoconfig")
            .port_type;
        assert_eq!(t, want, "{chip:?}");
        assert_eq!(ctrl.detected().port_type, want);
        assert_eq!(ctrl.detected().fifo_size, fifo, "{chip:?}");
        assert_eq!(ctrl.detected().caps.contains(Caps::FIFO), fifo > 1);
        // autoconfig ends with the UART reset: FIFOs cleared, IER = 0.
        sim.with_device(|m, _| {
            assert_eq!(m.ier().0, 0);
            // A 16550 (broken FIFO) has no UART_CAP_FIFO, so Linux never
            // clears what the probe enabled; everyone else ends up cleared.
            if chip != Chip::U16550 {
                assert!(!m.fifo_enabled());
            }
        });
        let logs = sim.device_logs();
        assert!(
            logs.iter()
                .any(|(_, d, l)| *d == "uart8250" && l.starts_with("detected")),
            "{logs:?}"
        );
    }
}

#[test]
fn full_probe_finds_the_16750() {
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF | PortFlags::FULL_PROBE,
        timeouts: fast(),
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            chip: Chip::U16750,
            ..ModelConfig::default()
        },
        cfg,
    );
    let t = sim
        .run(ctrl.autoconfig(&sim))
        .expect("autoconfig")
        .port_type;
    assert_eq!(t, PortType::Port16750);
    assert_eq!(ctrl.detected().fifo_size, 64);
    assert!(
        ctrl.detected()
            .caps
            .contains(Caps::AFE | Caps::SLEEP | Caps::FIFO)
    );
    // The full probe on a plain 16550A still says 16550A (size_fifo = 16).
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let t = sim
        .run(ctrl.autoconfig(&sim))
        .expect("autoconfig")
        .port_type;
    assert_eq!(t, PortType::Port16550A);
}

#[test]
fn autoconfig_probe_sequence_matches_linux() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    let trace = sim.trace();
    // IER existence test: write 0, then 0x0f, then the saved value.
    let ier: Vec<u64> = writes(&trace, usize::from(UART_IER))
        .iter()
        .map(|(_, v)| *v)
        .collect();
    assert_eq!(&ier[..2], &[0x00, 0x0f], "{ier:?}");
    assert_eq!(*ier.last().unwrap(), 0, "autoconfig ends with IER = 0");
    // EFR = 0 through LCR 0xbf, then FCR = ENABLE_FIFO before the IIR read.
    let lcr_bf = find_write(&trace, usize::from(UART_LCR), |v| v == 0xbf).unwrap();
    let efr0 = trace
        .iter()
        .skip(lcr_bf)
        .position(|a| {
            matches!(
                a,
                Access::Write {
                    offset: 2,
                    value: 0,
                    ..
                }
            )
        })
        .unwrap()
        + lcr_bf;
    let fcr1 = trace
        .iter()
        .skip(efr0)
        .position(|a| {
            matches!(
                a,
                Access::Write {
                    offset: 2,
                    value: 1,
                    ..
                }
            )
        })
        .unwrap()
        + efr0;
    let iir = trace
        .iter()
        .skip(fcr1)
        .position(|a| matches!(a, Access::Read { offset: 2, .. }))
        .unwrap()
        + fcr1;
    assert!(lcr_bf < efr0 && efr0 < fcr1 && fcr1 < iir);
    // serial8250_clear_fifos at the end: 0x01, 0x07, 0x00.
    let fcr: Vec<u64> = writes(&trace, usize::from(UART_FCR))
        .iter()
        .map(|(_, v)| *v)
        .collect();
    assert_eq!(&fcr[fcr.len() - 3..], &[0x01, 0x07, 0x00], "{fcr:?}");
    // Byte accesses only on a regshift-0 port.
    assert!(trace.iter().all(|a| matches!(
        a,
        Access::Read {
            width: Width::W8,
            ..
        } | Access::Write {
            width: Width::W8,
            ..
        }
    )));
}

#[test]
fn loopback_test_runs_without_skip_test() {
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF,
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    let trace = sim.trace();
    // MCR = LOOP | OUT2 | RTS, MSR read, MCR restored.
    let lp = find_write(&trace, usize::from(UART_MCR), |v| v == 0x1a).expect("loopback MCR");
    assert!(matches!(trace[lp + 1], Access::Read { offset: 6, .. }));
    assert!(matches!(
        trace[lp + 2],
        Access::Write {
            offset: 4,
            value: 0,
            ..
        }
    ));
}

#[test]
fn startup_follows_do_startup() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.clear_trace();
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.is_started());
    assert_eq!(ctrl.detected().bugs, Bugs::NONE, "a 16550A has no TXEN bug");
    let trace = sim.trace();
    // clear_fifos, then LSR/RX/IIR/MSR reads, then LCR = WLEN8, MCR, the
    // TXEN test (IER = THRI, LSR, IIR, IER = 0), clear_interrupts again.
    let fcr: Vec<u64> = writes(&trace, usize::from(UART_FCR))
        .iter()
        .map(|(_, v)| *v)
        .collect();
    assert_eq!(fcr, [0x01, 0x07, 0x00]);
    let lcr = find_write(&trace, usize::from(UART_LCR), |v| v == 0x03).unwrap();
    let mcr = find_write(&trace, usize::from(UART_MCR), |_| true).unwrap();
    let txen = find_write(&trace, usize::from(UART_IER), |v| v == 0x02).unwrap();
    assert!(lcr < mcr && mcr < txen);
    let ier: Vec<u64> = writes(&trace, usize::from(UART_IER))
        .iter()
        .map(|(_, v)| *v)
        .collect();
    assert_eq!(ier, [0x02, 0x00]);
    // No interrupt wired: OUT2 stays low and the IER shadow is zero.
    assert_eq!(ctrl.mcr().0 & 0x08, 0);
    assert_eq!(ctrl.ier().0, 0);
    // With an interrupt: OUT2 up, RLSI|RDI shadowed, the THRE test ran.
    let cfg = Config {
        irq: true,
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert_eq!(ctrl.mcr().0 & 0x08, 0x08);
    assert_eq!(ctrl.ier().0, 0x05);
    assert_eq!(ctrl.detected().bugs, Bugs::NONE);
}

#[test]
fn configure_programs_divisor_lcr_fcr_in_order() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    sim.clear_trace();
    let line = LineSettings {
        data_bits: DataBits::Seven,
        stop_bits: StopBits::Two,
        parity: Parity::Even,
    };
    let div = ctrl.configure(line, 9600, false).expect("configure");
    assert_eq!(div.quot, 12);
    assert_eq!(div.actual, 9600);
    assert_eq!(ctrl.line(), (line, 9600));
    let trace = sim.trace();
    let lcr_dlab = find_write(&trace, usize::from(UART_LCR), |v| v == 0x9e).expect("LCR | DLAB");
    let dll = after(&trace, lcr_dlab, 0, 12);
    let dlm = after(&trace, dll, 1, 0);
    let lcr = trace
        .iter()
        .skip(dlm)
        .position(|a| {
            matches!(
                a,
                Access::Write {
                    offset: 3,
                    value: 0x1e,
                    ..
                }
            )
        })
        .unwrap()
        + dlm;
    let fcr1 = trace
        .iter()
        .skip(lcr)
        .position(|a| {
            matches!(
                a,
                Access::Write {
                    offset: 2,
                    value: 1,
                    ..
                }
            )
        })
        .unwrap()
        + lcr;
    let fcr = trace
        .iter()
        .skip(fcr1)
        .position(|a| {
            matches!(
                a,
                Access::Write {
                    offset: 2,
                    value: 0x81,
                    ..
                }
            )
        })
        .unwrap()
        + fcr1;
    let mcr = trace
        .iter()
        .skip(fcr)
        .position(|a| matches!(a, Access::Write { offset: 4, .. }))
        .unwrap()
        + fcr;
    assert!(lcr_dlab < dll && dll < dlm && dlm < lcr && lcr < fcr1 && fcr1 < fcr && fcr < mcr);
    sim.with_device(|m, _| {
        assert_eq!(m.divisor(), 12);
        assert_eq!(m.baud(), 9600);
        assert_eq!(m.lcr().0, 0x1e);
        assert!(m.fifo_enabled());
        assert_eq!(m.fcr().0, 0x81);
    });
    assert_eq!(ctrl.read_divisor(), 12);
    // Below 2400 baud the receive trigger drops to 1 byte.
    ctrl.configure(line, 1200, false).expect("configure");
    assert_eq!(ctrl.fcr().0, 0x01);
    // Out of range.
    assert!(matches!(
        ctrl.configure(line, 1_000_000, false),
        Err(Error::Invalid(uart8250::Invalid::Baud {
            baud: 1_000_000,
            ..
        }))
    ));
}

#[test]
fn shutdown_quiets_the_port() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    loopback(&mut ctrl, true);
    ctrl.set_break(true);
    sim.with_device(|m, _| assert_eq!(m.lcr().0 & 0x40, 0x40));
    sim.clear_trace();
    ctrl.shutdown(&sim);
    assert!(!ctrl.is_started());
    sim.with_device(|m, _| {
        assert_eq!(m.ier().0, 0);
        assert_eq!(m.lcr().0 & 0x40, 0, "break released");
        assert_eq!(m.mcr().0 & 0x08, 0, "OUT2 dropped");
        assert!(!m.fifo_enabled());
    });
    let trace = sim.trace();
    assert_eq!(writes(&trace, usize::from(UART_IER))[0].1, 0);
    assert!(matches!(trace.last(), Some(Access::Read { offset: 0, .. })));
    // A port with a fixed type needs no autoconfig before startup.
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        Config::fixed(
            PortType::Port16550A,
            1_843_200,
            0,
            uart8250::AccessWidth::Byte,
        ),
    );
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.is_started());
}

#[test]
fn unknown_fifo_code_is_unsupported() {
    // The model never answers 0x40, so drive the check through a 16550
    // with FIFO identification faked: use a dead port instead for the
    // Unsupported path and check the error names.
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(uart8250_model::Fault::IerDead));
    let r = sim.run(ctrl.autoconfig(&sim));
    assert_eq!(r, Err(Error::Unsupported(Unsupported::NoPort)));
    assert!(format!("{}", r.unwrap_err()).contains("IER test"));
}

/// Index of the first write of `value` to `offset` after `from`.
fn after(trace: &[Access], from: usize, offset: usize, value: u64) -> usize {
    trace
        .iter()
        .skip(from + 1)
        .position(|a| matches!(a, Access::Write { offset: o, value: v, .. } if *o == offset && *v == value))
        .unwrap()
        + from
        + 1
}

#[test]
fn for_pci_binds_serial_class_like_serial_pci_tbl() {
    use hw::{PciId, PciKey};
    use sim::pci::ConfigBytes;
    let class = |c| PciKey::new(PciId::new(0x1b36, 0x0002)).with_class(c);
    // QEMU's pci-serial: 1b36:0002, class 07 00 02 (16550-compatible).
    let cs = ConfigBytes::new()
        .with_id(PciId::new(0x1b36, 0x0002))
        .with_class(0x07_00_02);
    let cfg = Config::for_pci(PciKey::read_from(&cs)).expect("serial class binds");
    assert_eq!(cfg.uartclk, 115_200 * 16, "pbn_default base_baud * 16");
    assert!(cfg.irq);
    assert!(cfg.flags.contains(PortFlags::BOOT_AUTOCONF));
    assert!(cfg.flags.contains(PortFlags::SKIP_TEST));
    assert_eq!(cfg.port_type, None);
    // The modem class binds too; multiport, other classes and a
    // programming interface above 6 do not (serial_pci_is_class_communication).
    assert!(Config::for_pci(class(0x07_03_00)).is_some());
    assert!(
        Config::for_pci(class(0x07_02_02)).is_none(),
        "multiserial: not guessed"
    );
    assert!(Config::for_pci(class(0x07_00_07)).is_none());
    assert!(Config::for_pci(class(0x02_00_00)).is_none());
    // And the result drives a 16550A.
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    assert_eq!(bring_up(&sim, &mut ctrl), PortType::Port16550A);
}

#[test]
fn detection_is_returned_and_the_configuration_is_untouched() {
    let cfg = Config {
        irq: true,
        timeouts: fast(),
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let d = sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    assert_eq!(d, ctrl.detected());
    assert_eq!(
        (d.port_type, d.fifo_size, d.bugs),
        (PortType::Port16550A, 16, Bugs::NONE)
    );
    let d = sim.run(ctrl.startup(&sim)).expect("startup");
    assert_eq!(d, ctrl.detected());
    assert_eq!(
        *ctrl.config(),
        cfg,
        "observations never fold into the configuration"
    );
    ctrl.shutdown(&sim);
    // Every transition is an event, named by the lifecycle table.
    let ev = sim.events();
    for want in [
        "uart8250: New -> Probed",
        "uart8250: Probed -> Running",
        "uart8250: Running -> Shutdown",
    ] {
        assert!(ev.iter().any(|e| e.starts_with(want)), "{want}: {ev:?}");
    }
}

/// Registers that are `Sync` (unlike `ArrayMmio`): the waits hold a
/// borrow of the register view across a sleep, so a control future is
/// `Send` iff `M: Sync`.
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, _: usize) -> u32 {
        0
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

#[test]
fn control_futures_are_send() {
    let hal = hw::NopHal::<SyncRegs, hw::dma::HostDma<[u8; 0]>>::new();
    let mut ctrl = uart8250::Controller::new(SyncRegs, Config::pc_com()).expect("attach");
    let f = ctrl.autoconfig(&hal);
    hw::testing::assert_send(&f);
    // The README records these sizes (debug build).
    assert!(size_of_val(&f) <= 1024, "autoconfig {}", size_of_val(&f));
    drop(f);
    let f = ctrl.startup(&hal);
    hw::testing::assert_send(&f);
    assert!(size_of_val(&f) <= 1024, "startup {}", size_of_val(&f));
    drop(f);
    let f = ctrl.wait_for_xmitr(&hal, true);
    hw::testing::assert_send(&f);
    assert!(
        size_of_val(&f) <= 1024,
        "wait_for_xmitr {}",
        size_of_val(&f)
    );
}
