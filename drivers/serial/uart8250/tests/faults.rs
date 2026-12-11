//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within Linux's time bounds.

mod common;

use common::*;
use uart8250::ctrl::Config;
use uart8250::quirks::{Bugs, PortFlags};
use uart8250::{Error, Unsupported, Wait};
use uart8250_model::{Fault, ModelConfig};

fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::pc_com()
    }
}

#[test]
fn dead_port_is_no_port() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::IerDead));
    assert_eq!(
        sim.run(ctrl.autoconfig(&sim)),
        Err(Error::Unsupported(Unsupported::NoPort))
    );
    // UPF_BUGGY_UART skips the test and detects anyway.
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF | PortFlags::SKIP_TEST | PortFlags::BUGGY_UART,
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.with_device(|m, _| m.inject(Fault::IerDead));
    assert!(sim.run(ctrl.autoconfig(&sim)).is_ok());
}

#[test]
fn vanished_port_is_controller_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.autoconfig(&sim)), Err(Error::Gone));
    // After detection: the LSR safety check in startup, the LSR wait.
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.startup(&sim)), Err(Error::Gone));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("LSR safety check"))
    );
    assert_eq!(
        sim.run(ctrl.write_byte_blocking(&sim, b'x')),
        Err(Error::Gone)
    );
    assert_eq!(
        sim.run(ctrl.read_byte_blocking(&sim, ms(1))),
        Err(Error::Gone)
    );
}

#[test]
fn loopback_failure_without_skip_test() {
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF,
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.with_device(|m, _| m.inject(Fault::NoLoopback));
    assert_eq!(
        sim.run(ctrl.autoconfig(&sim)),
        Err(Error::Unsupported(Unsupported::NoLoopback))
    );
    // The PC flags skip the test and the port is found anyway.
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::NoLoopback));
    assert!(sim.run(ctrl.autoconfig(&sim)).is_ok());
}

#[test]
fn stuck_transmitter_times_out_in_two_frame_times() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::ThreStuck));
    let t0 = sim.now();
    let r = sim.run(ctrl.write_byte_blocking(&sim, b'x'));
    let waited = sim.now().since(t0);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::TxEmpty,
                ..
            })
        ),
        "{r:?}"
    );
    // frame_time at 115200 8N1 is 86.8 us; the bound is twice that.
    let bound = ctrl.xmitr_timeout();
    assert!(bound >= us(173) && bound <= us(174), "{bound:?}");
    assert!(waited >= bound && waited < bound * 3, "{waited:?}");
    assert!(format!("{}", r.unwrap_err()).contains("transmitter empty"));
    assert_eq!(ctrl.write_fifo(b"x"), 0, "the data path refuses too");
    // Before configure the fallback bound of 10 ms applies.
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.with_device(|m, _| m.inject(Fault::ThreStuck));
    assert_eq!(ctrl.xmitr_timeout(), ms(10));
    let t0 = sim.now();
    assert!(sim.run(ctrl.write_byte_blocking(&sim, b'x')).is_err());
    assert!(sim.now().since(t0) >= ms(10));
}

#[test]
fn thre_bug_is_detected_when_an_irq_is_wired() {
    let cfg = Config {
        irq: true,
        ..fast_cfg()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.with_device(|m, _| m.inject(Fault::NoThreReassert));
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.detected().bugs.contains(Bugs::THRE));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("THRE is not reasserted"))
    );
    // UPF_BUG_THRE assumes it without the test.
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF | PortFlags::SKIP_TEST | PortFlags::BUG_THRE,
        ..fast_cfg()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.detected().bugs.contains(Bugs::THRE));
}

#[test]
fn txen_bug_is_detected_and_skippable() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    sim.with_device(|m, _| m.inject(Fault::TxenNoIrq));
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.detected().bugs.contains(Bugs::TXEN));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("bad tx status workarounds"))
    );
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF | PortFlags::SKIP_TEST | PortFlags::NO_TXEN_TEST,
        ..fast_cfg()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.with_device(|m, _| m.inject(Fault::TxenNoIrq));
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(!ctrl.detected().bugs.contains(Bugs::TXEN));
}

#[test]
fn clear_and_reinit_fifos_restores_fcr() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.push_rx(&[1, 2, 3]));
    sim.clear_trace();
    ctrl.clear_and_reinit_fifos();
    let fcr: Vec<u64> = writes(&sim.trace(), 2).iter().map(|(_, v)| *v).collect();
    assert_eq!(fcr, [0x01, 0x07, 0x00, 0x81]);
    sim.with_device(|m, _| {
        assert_eq!(m.rx_pending(), 0);
        assert!(m.fifo_enabled());
    });
    assert_eq!(ctrl.read_byte(), None);
}

/// Fault-sweep findings: `autoconfig` decided on values a departed chip
/// read as all ones. Each case takes the chip away just before the read
/// that decides, found from an intact run's trace.
mod gone_mid_autoconfig {
    use super::*;
    use probe::fault::{Faulty, GoneAfter};
    use sim::Access;
    use uart8250::PortType;
    use uart8250::ctrl::Controller;
    use uart8250::regs::{UART_IER, UART_MSR, UART_SCR};
    use uart8250_model::Chip;

    /// The access index of the `nth` read of register `reg` in an intact
    /// `autoconfig` of `chip` under `cfg`.
    fn nth_read(chip: Chip, cfg: Config, reg: u8, nth: usize) -> u64 {
        let (sim, mut ctrl) = world_with(
            ModelConfig {
                chip,
                ..ModelConfig::default()
            },
            cfg,
        );
        sim.run(ctrl.autoconfig(&sim)).unwrap();
        let t = sim.trace();
        let accesses = t.iter().filter(|a| !matches!(a, Access::Fence(_)));
        accesses
            .enumerate()
            .filter(
                |(_, a)| matches!(a, Access::Read { offset, .. } if *offset == usize::from(reg)),
            )
            .nth(nth)
            .unwrap()
            .0 as u64
    }

    fn autoconfig_gone_at(chip: Chip, cfg: Config, k: u64) -> Result<PortType, Error> {
        let (sim, _) = world_with(
            ModelConfig {
                chip,
                ..ModelConfig::default()
            },
            cfg,
        );
        let m = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
        let mut ctrl = Controller::new(&m, cfg).unwrap();
        sim.run(ctrl.autoconfig(&sim)).map(|d| d.port_type)
    }

    #[test]
    fn during_the_ier_test_is_gone_not_no_port() {
        // linux: autoconfig() calls it "no port" either way; the IER read
        // back as 0xff after writing 0 is no register at all.
        let cfg = Config::pc_com();
        let k = nth_read(Chip::U16550A, cfg, UART_IER, 1);
        assert_eq!(autoconfig_gone_at(Chip::U16550A, cfg, k), Err(Error::Gone));
    }

    #[test]
    fn during_the_loopback_test_is_gone_not_no_loopback() {
        let cfg = Config {
            flags: PortFlags::BOOT_AUTOCONF,
            ..Config::pc_com()
        };
        let k = nth_read(Chip::U16550A, cfg, UART_MSR, 0);
        assert_eq!(autoconfig_gone_at(Chip::U16550A, cfg, k), Err(Error::Gone));
    }

    #[test]
    fn during_the_scratch_test_is_gone_not_an_8250() {
        let cfg = Config::pc_com();
        let k = nth_read(Chip::U16450, cfg, UART_SCR, 1);
        assert_eq!(autoconfig_gone_at(Chip::U16450, cfg, k), Err(Error::Gone));
    }

    #[test]
    fn an_empty_bus_with_the_ier_test_skipped_is_gone_not_a_16550a() {
        // UPF_BUGGY_UART skips the IER test; IIR 0xff used to decode as
        // the 16550A FIFO code.
        let cfg = Config {
            flags: PortFlags::BOOT_AUTOCONF | PortFlags::SKIP_TEST | PortFlags::BUGGY_UART,
            ..Config::pc_com()
        };
        assert_eq!(autoconfig_gone_at(Chip::U16550A, cfg, 0), Err(Error::Gone));
    }
}

#[test]
fn a_departed_port_receives_nothing() {
    // Fault-sweep finding: LSR 0xff has DR set, so read_byte returned
    // (0xff, every error flag) forever and a drain loop never ended.
    // Linux bounds serial8250_rx_chars() at 256 per interrupt; here the
    // all-ones LSR is no data at all.
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    assert!(!ctrl.rx_ready());
    assert_eq!(ctrl.read_byte(), None);
    assert_eq!(drain_rx(&sim, &mut ctrl, 1, ms(1)).len(), 0);
    assert!(!ctrl.take_irq().event.is_pending());
}
