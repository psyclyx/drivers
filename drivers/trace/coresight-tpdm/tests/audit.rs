//! Register ordering and surprise removal on every access boundary.
use coresight_tpdm::regs::MAP;
use coresight_tpdm::{
    Bank, Basic, Continuous, Controller, Datasets, Discrete, Error, General, Integration, Lanes,
    Msrs, Options, Program, Selector, Tenure,
};
use coresight_tpdm_model::{Model, ModelConfig};
use hw::AmbaId;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            clock: true,
            ..ModelConfig::default().datasets(Datasets(0x7e))
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let io = Integration {
            identity: Some(AmbaId(0x000b_b968)),
            options: Options::CLOCK | Options::DSB_LATE,
        };
        let mut c = Controller::new(m, io);
        let mut basic = Basic::default();
        basic.counters.apb = true;
        basic.counters.interrupts = 4;
        let mut tenure = Tenure::default();
        tenure.counters.apb = true;
        let signals = Discrete::default();
        let cmb = Continuous {
            lanes: Some(Lanes {
                select: 7,
                trigger: 1,
            }),
            ..Continuous::default()
        };
        let program = Program {
            general: &[General {
                index: 15,
                value: 77,
            }],
            basic: Some(&basic),
            tenure: Some(&tenure),
            discrete: Some(&signals),
            continuous: Some(&cmb),
        };
        c.start(&s, &program)?;
        c.set_counter(&s, Selector::Basic(2), u64::MAX)?;
        c.enable(&s, Bank::Basic, 4, true)?;
        c.increment(&s, Bank::Basic, 4)?;
        c.counter(&s, Selector::Basic(2))?;
        c.capture(&s, Bank::Basic)?;
        c.shadow(&s, Bank::Basic, 2)?;
        c.overflow(&s, true)?;
        c.reset(&s, Bank::Tenure)?;
        c.sample(&s, 1, false)?;
        c.mark(&s, 99)?;
        c.stop(&s)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

fn second(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let mut cfg = ModelConfig::default();
    cfg.management.pid = AmbaId(0x001f_0e00);
    let s = Sim::new(
        Model::new(cfg.datasets(Datasets::DSB | Datasets::CMB)),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(m, Integration::default()).with_msrs(Msrs {
            discrete: 32,
            continuous: 12,
        })?;
        let signals = Discrete::default();
        let cmb = Continuous::default();
        let program = Program {
            discrete: Some(&signals),
            continuous: Some(&cmb),
            ..Program::default()
        };
        c.start(&s, &program)?;
        c.stop(&s)
    })();
    (s, result)
}
#[test]
fn second_part_audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = second(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &MAP).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match second(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
