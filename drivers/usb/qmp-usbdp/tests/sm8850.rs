//! USB half of the SM8850's PHY: its own PCS placement, power domain and
//! device tree program. The values here are synthetic.
mod common;
use common::S;
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
    query,
};
use qmp_usbdp::{
    Config, Controller, Error, Invalid, Layout, Mode, Orientation, Resource, Result, Route, State,
    Unsupported, UsbProgram, Wake, Write, regs as r,
};
use qmp_usbdp_model::{ModelConfig, resources};
use sim::{DMA_BASE, Interruption, Sim};

/// First and last registers of each bank the device tree writes.
const PROGRAM: &[Write] = &[
    Write::new(0x1000, 0xc0),
    Write::new(0x1bf8, 0x08),
    Write::new(0x1ec4, 0xc4),
    Write::new(0x1fec, 0x10),
    Write::new(0x2118, 0xf8),
    Write::new(0x2144, 0x00),
];
const COMBO: Route = Route {
    mode: Mode::UsbCombo,
    orientation: Orientation::Reverse,
};

fn sim(external: Option<Orientation>) -> S {
    Sim::new(
        qmp_usbdp_model::QmpModel::new(ModelConfig {
            layout: Layout::SM8850,
            external,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}
fn bounded<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(25), f).expect("bounded")
}

async fn session(
    s: &S,
    mmio: impl Mmio,
    set: &mut impl AsyncFnMut(Resource, bool) -> bool,
) -> Result<()> {
    let mut phy = Controller::new(mmio, Config::sm8850(PROGRAM))?;
    let result = async {
        for wake in [Wake::SuperSpeed, Wake::Receiver] {
            phy.start(s, set, COMBO).await?;
            assert!(phy.usb_ready()?);
            phy.suspend(s, set, wake).await?;
            s.with_device(|m, _| m.wake(wake == Wake::SuperSpeed));
            let irq = phy.resume(s, set).await?;
            assert_ne!(irq.0, 0);
            phy.stop(s, set).await?;
        }
        Ok(())
    }
    .await;
    phy.stop(s, set).await?;
    result
}

#[test]
fn a_full_session_is_ordered_and_audited() {
    let s = sim(None);
    bounded(&s, session(&s, s.mmio(), &mut resources(&s))).unwrap();
    let records = s.records();
    for map in [r::QMP, r::QMP_V8] {
        assert!(audit::fences(&records, map).next().is_none());
        assert!(audit::sync(&records, map).next().is_none());
    }
    let trace = s.trace();
    for write in PROGRAM {
        assert_eq!(query::count_writes(&trace, write.reg.offset), 2);
    }
    // Vendor order: the common reset pulses before the port select.
    let common: Vec<_> = query::writes(&trace, r::DP_COM_SW_RESET.offset)
        .map(|(_, value)| value)
        .take(3)
        .collect();
    assert_eq!(common, [1, 0, 0]);
    s.with_device(|m, _| {
        assert_eq!(m.violations(), 0);
        assert_eq!(m.votes(), []);
        assert_eq!(m.history().first(), Some(&(Resource::Domain, true)));
        assert_eq!(m.history().last(), Some(&(Resource::Domain, false)));
    });
}

#[test]
fn suspend_drops_the_domain_but_keeps_the_rails() {
    let s = sim(None);
    let mut set = resources(&s);
    let mut phy = Controller::new(s.mmio(), Config::sm8850(PROGRAM)).unwrap();
    bounded(&s, phy.start(&s, &mut set, COMBO)).unwrap();
    bounded(&s, phy.suspend(&s, &mut set, Wake::Receiver)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.votes(), [Resource::Vdd, Resource::Core]);
        assert!(!m.held(Resource::Domain));
    });
    bounded(&s, phy.resume(&s, &mut set)).unwrap();
    assert_eq!(phy.state(), State::Running);
    bounded(&s, phy.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn an_external_display_owner_keeps_the_common_block() {
    let s = sim(Some(Orientation::Normal));
    let mut set = resources(&s);
    let mut phy = Controller::new(s.mmio(), Config::sm8850(PROGRAM)).unwrap();
    let route = Route {
        mode: Mode::ExternalDp,
        orientation: Orientation::Normal,
    };
    bounded(&s, phy.start(&s, &mut set, route)).unwrap();
    assert!(phy.usb_ready().unwrap());
    bounded(&s, phy.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn local_dp_and_foreign_programs_are_refused_before_io() {
    let s = sim(None);
    let mut set = resources(&s);
    let mut phy = Controller::new(s.mmio(), Config::sm8850(PROGRAM)).unwrap();
    for mode in [Mode::Dp, Mode::UsbDp] {
        let route = Route { mode, ..COMBO };
        assert_eq!(
            bounded(&s, phy.start(&s, &mut set, route)),
            Err(Error::Unsupported(Unsupported::Dp))
        );
        assert_eq!(phy.state(), State::Attached);
    }
    let tables = Config {
        program: UsbProgram::V3(&[]),
        ..Config::sm8850(&[])
    };
    assert!(matches!(
        Controller::new(s.mmio(), tables),
        Err(Error::Invalid(Invalid::Program))
    ));
    for offset in [
        0x1001, 0x1c00, 0x1e00, 0x1e40, 0x2000, 0x2108, 0x2114, 0x2200,
    ] {
        let bad = [Write::new(offset, 0)];
        assert!(matches!(
            Controller::new(s.mmio(), Config::sm8850(&bad)),
            Err(Error::Invalid(Invalid::Register(x))) if x == offset
        ));
    }
    assert_eq!(s.records(), []);
    s.with_device(|m, _| assert_eq!(m.history(), []));
}

#[test]
fn removal_at_every_access() {
    let run = |k| {
        let s = sim(None);
        let gone = Removal::after(k);
        let mmio = Faulty::new(s.mmio(), &gone);
        let result = bounded(&s, session(&s, mmio, &mut resources(&s)));
        if gone.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| {
            assert_eq!(m.votes(), []);
            assert!(!m.held(Resource::Domain));
        });
        gone.accesses()
    };
    let accesses = run(u64::MAX);
    println!("SM8850 accesses {accesses}");
    for k in 0..=accesses {
        run(k);
    }
}

#[test]
fn an_interrupted_domain_vote_is_reconciled() {
    let run = |nth| {
        let s = sim(None);
        let mut cut = Interruption::new(nth);
        let mut set = async |resource, on| {
            cut.around(|| s.with_device(|m, _| m.held(resource) == on || m.resource(resource, on)))
                .await
        };
        let mut phy = Controller::new(s.mmio(), Config::sm8850(PROGRAM)).unwrap();
        let outcome = s.run_within(ms(25), async {
            phy.start(&s, &mut set, COMBO).await?;
            phy.suspend(&s, &mut set, Wake::SuperSpeed).await?;
            phy.resume(&s, &mut set).await?;
            phy.stop(&s, &mut set).await
        });
        match outcome {
            Some(result) => result.unwrap(),
            None => bounded(&s, phy.stop(&s, &mut set)).unwrap(),
        }
        s.with_device(|m, _| {
            assert_eq!(m.votes(), [], "boundary {nth}");
            assert!(!m.held(Resource::Domain), "boundary {nth}");
            assert_eq!(m.violations(), 0, "boundary {nth}");
        });
        cut.count()
    };
    for nth in 1..=run(0) {
        run(nth);
    }
}
