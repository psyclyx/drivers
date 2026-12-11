//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up and the data path (also on a `regshift 2` dword port, with the
//! strided map), and a surprise-removal sweep that takes the UART away
//! after every access of bring-up, for each chip the model emulates.

mod common;

use core::future::Future;
use core::pin::pin;
use core::time::Duration;

use common::*;
use hw::error::Kind;
use hw::regmap::RegMap;
use probe::fault::{Faulty, GoneAfter, Plan};
use sim::{DMA_BASE, Sim, SimMmio};
use uart8250::ctrl::{Config, Controller, Detected};
use uart8250::regs::{Lsr, map};
use uart8250::wire::{Divisor, LineSettings};
use uart8250::{AccessWidth, PortFlags, PortType, Result};
use uart8250_model::{Chip, ModelConfig, Uart8250Model};

/// Run `fut` under `sim`, failing if it is still pending after `limit` of
/// virtual time: a wait that never sees the device gone would spin here.
fn run_within<F: Future>(sim: &S, limit: Duration, fut: F) -> F::Output {
    let t0 = sim.now();
    let mut fut = pin!(fut);
    sim.run(core::future::poll_fn(|cx| {
        assert!(
            sim.now().since(t0) <= limit,
            "still pending after {limit:?}"
        );
        fut.as_mut().poll(cx)
    }))
}

/// What bring-up returns: autoconfig's and startup's findings, the
/// divisor, and the `LSR` the drain wait ended on.
type Up = (Detected, Detected, Divisor, Lsr);

/// `autoconfig`, `startup`, 115200 8N1, two bytes out and the drain:
/// every step a console takes, over any register block.
fn up<M: hw::Mmio>(sim: &S, ctrl: &mut Controller<M>) -> Result<Up> {
    let found = run_within(sim, ms(500), ctrl.autoconfig(sim))?;
    let started = run_within(sim, ms(500), ctrl.startup(sim))?;
    let div = ctrl.configure(LineSettings::EIGHT_N1, BAUD, false)?;
    for b in *b"ok" {
        run_within(sim, ms(500), ctrl.write_byte_blocking(sim, b))?;
    }
    let lsr = run_within(sim, ms(500), ctrl.wait_for_xmitr(sim, true))?;
    Ok((found, started, div, lsr))
}

fn model(chip: Chip, regshift: u8) -> S {
    Sim::new(
        Uart8250Model::new(ModelConfig {
            chip,
            regshift,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}

fn faulty<P: Plan>(sim: &S, plan: P) -> Faulty<SimMmio<Uart8250Model>, P> {
    Faulty::new(sim.mmio(), plan)
}

fn configs() -> Vec<(Chip, Config)> {
    let probe_all = Config {
        flags: PortFlags::BOOT_AUTOCONF.with(PortFlags::FULL_PROBE),
        irq: true,
        timeouts: fast(),
        ..Config::pc_com()
    };
    let mut v = vec![
        (Chip::U16550A, Config::pc_com()),
        (Chip::U8250, Config::pc_com()),
        (Chip::U16450, Config::pc_com()),
        (Chip::U16550, Config::pc_com()),
    ];
    for chip in [Chip::U16550A, Chip::U16750, Chip::U16450] {
        v.push((chip, probe_all));
    }
    v
}

fn audit(sim: &S, map: RegMap) {
    let t = sim.records();
    assert_eq!(probe::audit::fences(&t, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
}

#[test]
fn bring_up_and_data_path_pass_the_fence_and_sync_audits() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    up(&sim, &mut ctrl).unwrap();
    loopback(&mut ctrl, true);
    ctrl.write_fifo(b"0123456789");
    drain_rx(&sim, &mut ctrl, 10, ms(5));
    let irq = ctrl.take_irq();
    ctrl.on_irq(irq);
    ctrl.shutdown(&sim);
    audit(&sim, map::UART8250);
}

#[test]
fn a_regshift_2_dword_port_passes_the_audits_against_the_strided_map() {
    let sim = model(Chip::U16550A, 2);
    let cfg = Config {
        regshift: 2,
        width: AccessWidth::Dword,
        ..Config::pc_com()
    };
    let mut ctrl = Controller::new(sim.mmio(), cfg).unwrap();
    up(&sim, &mut ctrl).unwrap();
    ctrl.write_fifo(b"abc");
    sim.advance(ms(1));
    audit(&sim, map::for_port(2, AccessWidth::Dword).unwrap());
    // Every access lands on a named row of the strided map.
    for a in sim.trace() {
        if let sim::Access::Read { offset, .. } | sim::Access::Write { offset, .. } = a {
            assert!(
                hw::regmap::lookup(map::UART8250_MEM32, offset).is_some(),
                "{offset:#x}"
            );
        }
    }
}

/// The UART leaves after `k` accesses, for every `k` bring-up makes and
/// every probe path: bring-up fails with `Gone` (never a timeout, a panic
/// or a port type decoded from all ones) or, when only trailing writes
/// were lost, returns what the intact chip returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    for (chip, cfg) in configs() {
        let sim = model(chip, 0);
        let m = faulty(&sim, ());
        let clean = up(&sim, &mut Controller::new(&m, cfg).unwrap()).unwrap();
        let n = m.accesses();
        assert!(n > 20, "{chip:?}: {n}");
        for k in 0..=n {
            let sim = model(chip, 0);
            let m = faulty(&sim, GoneAfter { accesses: k });
            let r = up(&sim, &mut Controller::new(&m, cfg).unwrap());
            match r {
                Ok(v) => assert_eq!(v, clean, "{chip:?} k = {k}: Ok with a different result"),
                Err(e) => assert_eq!(e.kind(), Kind::Gone, "{chip:?} k = {k}: {e:?}"),
            }
        }
    }
}

#[test]
fn a_fixed_type_port_that_is_gone_fails_startup() {
    let sim = model(Chip::U16550A, 0);
    sim.with_device(|m, _| m.vanish());
    let cfg = Config::fixed(PortType::Port16550A, 1_843_200, 0, AccessWidth::Byte);
    let mut ctrl = Controller::new(sim.mmio(), cfg).unwrap();
    let r = sim.run(ctrl.startup(&sim));
    assert_eq!(r.map(|_| ()), Err(uart8250::Error::Gone));
}

/// The same sweep over `autoconfig` alone: the port type it reports is
/// never decoded from an all-ones read (startup's `LSR` check would hide
/// that in the whole bring-up).
#[test]
fn gone_during_autoconfig_never_yields_a_port_type() {
    for (chip, cfg) in configs() {
        let sim = model(chip, 0);
        let m = faulty(&sim, ());
        let mut ctrl = Controller::new(&m, cfg).unwrap();
        let clean = run_within(&sim, ms(500), ctrl.autoconfig(&sim)).unwrap();
        let n = m.accesses();
        for k in 0..=n {
            let sim = model(chip, 0);
            let m = faulty(&sim, GoneAfter { accesses: k });
            let mut ctrl = Controller::new(&m, cfg).unwrap();
            match run_within(&sim, ms(500), ctrl.autoconfig(&sim)) {
                Ok(v) => assert_eq!(v, clean, "{chip:?} k = {k}: Ok with a different result"),
                Err(e) => assert_eq!(e.kind(), Kind::Gone, "{chip:?} k = {k}: {e:?}"),
            }
        }
    }
}
