//! Register ordering and surprise removal on every access boundary.
use coresight::TraceId;
use coresight_tpda::{Config, Controller, Error, Flush, Format, Mode, regs::MAP};
use coresight_tpda_model::{Fault, Model, ModelConfig};
use hw::AmbaId;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, second: bool) -> (Sim<Model>, Result<(), Error>) {
    let mut model = ModelConfig::default();
    if second {
        model.management.pid = AmbaId(0x000f_0f00);
    }
    let s = Sim::new(Model::new(model), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut cfg = Config::new(TraceId::new(39).unwrap());
        cfg.connect(2, Format::DEFAULT)?;
        cfg.connect(31, Format::DEFAULT)?;
        cfg.mode |= Mode::TRIG_FLAG_TS;
        if !second {
            cfg.frequency = Some(19_200_000);
        }
        let mut c = Controller::new(m, cfg)?;
        c.start(&s)?;
        c.acquire(&s, 31)?;
        c.acquire(&s, 2)?;
        c.flush(&s, Flush::All)?;
        c.flush_status()?;
        s.with_device(|m, _| m.complete(0, 0));
        c.suspend(&s)?;
        s.with_device(|m, _| m.inject(Fault::PowerLoss));
        c.resume(&s)?;
        c.flush(&s, Flush::Ports(4))?;
        s.with_device(|m, _| m.complete(4, 0));
        c.release(&s, 2)?;
        c.stop(&s)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    for second in [false, true] {
        check(second);
    }
}
fn check(second: bool) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, second);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &MAP).count(), 0);
    assert_eq!(audit::sync(&trace, &MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, second).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
