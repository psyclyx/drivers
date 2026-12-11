//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within Linux's time bounds.

mod common;

use common::*;
use pure_uart8250::ctrl::Config;
use pure_uart8250::quirks::{Bugs, PortFlags};
use pure_uart8250::{Error, Unsupported, Wait};
use pure_uart8250_model::{Fault, ModelConfig};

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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    sim.with_device(|m, _| m.inject(Fault::IerDead));
    assert!(sim.run(ctrl.autoconfig(&sim)).is_ok());
}

#[test]
fn vanished_port_is_controller_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.autoconfig(&sim)), Err(Error::ControllerGone));
    // After detection: the LSR safety check in startup, the LSR wait.
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.startup(&sim)), Err(Error::ControllerGone));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("LSR safety check"))
    );
    assert_eq!(
        sim.run(ctrl.write_byte_blocking(&sim, b'x')),
        Err(Error::ControllerGone)
    );
    assert_eq!(
        sim.run(ctrl.read_byte_blocking(&sim, ms(1))),
        Err(Error::ControllerGone)
    );
}

#[test]
fn loopback_failure_without_skip_test() {
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF,
        ..Config::pc_com()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    sim.with_device(|m, _| m.inject(Fault::NoThreReassert));
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.bugs().contains(Bugs::THRE));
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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.bugs().contains(Bugs::THRE));
}

#[test]
fn txen_bug_is_detected_and_skippable() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    sim.with_device(|m, _| m.inject(Fault::TxenNoIrq));
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(ctrl.bugs().contains(Bugs::TXEN));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("bad tx status workarounds"))
    );
    let cfg = Config {
        flags: PortFlags::BOOT_AUTOCONF | PortFlags::SKIP_TEST | PortFlags::NO_TXEN_TEST,
        ..fast_cfg()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    sim.with_device(|m, _| m.inject(Fault::TxenNoIrq));
    sim.run(ctrl.autoconfig(&sim)).expect("autoconfig");
    sim.run(ctrl.startup(&sim)).expect("startup");
    assert!(!ctrl.bugs().contains(Bugs::TXEN));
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
