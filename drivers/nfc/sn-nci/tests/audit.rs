//! Register ordering, surprise removal and cancellation at every boundary.
mod common;
use adapter::regs::GENI;
use common::*;
use core::pin::pin;
use hw::exec::step;
use i2c_model::{PauseAfter, TargetBus};
use nci::op;
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::GeniModel;
use sim::{DMA_BASE, Sim};
use sn_nci::{ADDRESS, Config, Controller, Error, Io, Origin};
use sn_nci_model::{ModelConfig, Sn};

const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}
fn run(plan: &Removal) -> (Sim<GeniModel>, Result<(), Error>) {
    let chip = Sn::new(ModelConfig::SN220);
    let mut dev = GeniModel::new(qcom_geni_model::ModelConfig::new(3));
    dev.i2c = TargetBus::new().with(ADDRESS, chip.clone());
    let s = Sim::new(dev, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            let mut c = Controller::new(Config::new(pins(false)));
            let mut pads = chip.pads();
            let mut scratch = [0; 258];
            let mut io = Io {
                bus: &mut b,
                gpio: &mut pads,
                hal: &s,
                scratch: &mut scratch,
            };
            c.power_on(&mut io).await?;
            c.identify(&mut io).await?;
            c.start(&mut io).await?;
            c.command(&mut io, op::DISCOVER_MAP, &[0], |_| {}).await?;
            c.element_reset(&mut io, Origin::Nfc, |_| {}).await?;
            c.power_off(&mut io).await?;
            b.stop(&s).await.map_err(transport)
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 100);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

/// Drop a command after each transfer. The controller then refuses to go
/// on until a reset, after which everything works.
#[test]
fn cancellation_at_every_transfer() {
    let mut cut = 0;
    for nth in 1.. {
        let (mut w, mut c) = started();
        let mut bus = PauseAfter::new(&mut w.bus, nth);
        let mut io = Io {
            bus: &mut bus,
            gpio: &mut w.pads,
            hal: &w.sim,
            scratch: &mut w.scratch,
        };
        let done = step(pin!(c.command(&mut io, op::DISCOVER_MAP, &[0], |_| {}))).is_ready();
        if done {
            assert!(!c.must_reset());
            break;
        }
        cut += 1;
        assert!(c.must_reset(), "transfer {nth}");
        w.go(async |io| c.reset(io).await).unwrap();
        w.go(async |io| c.start(io).await).unwrap();
        w.go(async |io| {
            c.command(io, op::DISCOVER_MAP, &[0], |_| {})
                .await
                .map(|_| ())
        })
        .unwrap();
    }
    // The command, the header and the body.
    assert_eq!(cut, 3);
}

/// Stop the whole bring-up at every millisecond. Repeating it succeeds.
#[test]
fn interrupted_bring_up_repeats() {
    for limit in 0..200 {
        let mut w = World::new(ModelConfig::SN220);
        let mut c = Controller::new(Config::new(pins(false)));
        let mut io = Io {
            bus: &mut w.bus,
            gpio: &mut w.pads,
            hal: &w.sim,
            scratch: &mut w.scratch,
        };
        let whole = async {
            c.power_on(&mut io).await?;
            c.identify(&mut io).await?;
            c.start(&mut io).await.map(|_| ())
        };
        let done = w.sim.run_within(hw::time::ms(limit), whole);
        if let Some(r) = done {
            r.unwrap();
            assert!(limit > 50);
            return;
        }
        w.go(async |io| {
            c.power_off(io).await?;
            c.power_on(io).await?;
            c.identify(io).await?;
            c.start(io).await
        })
        .unwrap();
        assert_eq!(w.chip.state().invalid, 0);
    }
    panic!("bring-up took too long");
}
