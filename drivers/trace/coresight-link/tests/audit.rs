//! Both link types across clock loss and removal.
use coresight_link::{
    Config, Controller, Error, Funnel,
    regs::{FUNNEL_MAP, REPLICATOR_MAP},
};
use coresight_link_model::{Fault, Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal, cfg: Config, model: ModelConfig) -> (Sim<Model>, Result<(), Error>) {
    let h = Sim::new(Model::new(model), DMA_BASE);
    let m = Faulty::new(h.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(m, cfg)?;
        c.start(&h)?;
        c.acquire(&h, 0)?;
        c.acquire(&h, 1)?;
        c.suspend(&h)?;
        h.with_device(|m, _| m.inject(Fault::PowerLoss));
        c.resume(&h)?;
        c.release(&h, 1)?;
        c.release(&h, 0)?;
        c.stop(&h)
    })();
    (h, result)
}
#[test]
fn ordering_and_removal() {
    for (cfg, model, map) in [
        (
            Config::Funnel(Funnel::linux(7)),
            ModelConfig::funnel(),
            &FUNNEL_MAP,
        ),
        (
            Config::Replicator,
            ModelConfig::replicator(),
            &REPLICATOR_MAP,
        ),
    ] {
        let plan = Removal::after(u64::MAX);
        let (h, r) = run(&plan, cfg, model);
        r.unwrap();
        let records = h.records();
        assert_eq!(audit::fences(&records, map).count(), 0);
        assert_eq!(audit::sync(&records, map).count(), 0);
        assert!(plan.accesses() > 50);
        println!("{cfg:?} {} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let gone = Removal::after(k);
            let result = run(&gone, cfg, model).1;
            if gone.lost_reads() == 0 {
                result.unwrap();
            } else {
                assert_eq!(result, Err(Error::Gone), "k={k}");
            }
        }
    }
}
