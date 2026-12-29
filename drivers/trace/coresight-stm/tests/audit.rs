//! Register ordering and surprise removal on every access boundary.
use coresight::TraceId;
use coresight_stm::{Config, Controller, Error, Events, Port, Producer, regs::MAP};
use coresight_stm_model::{Model, STIMULUS};
use hw::Window;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut cfg = Config::new(TraceId::new(15).unwrap(), 32);
            cfg.events = Some(Events {
                bank: 1,
                enable: u32::MAX,
                triggers: 7,
            });
            let mut c = Controller::new(&m, Window::new(&m, STIMULUS), cfg)?;
            c.start(&s)?;
            c.basic(Port::new(3), b"power on")?;
            c.ports(&s, 5)?;
            c.basic(Port::new(0), b"provision")?;
            c.frame(Port::new(0), Producer::Diag, b"power off")?;
            c.stop(&s).await?;
            Ok(())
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
