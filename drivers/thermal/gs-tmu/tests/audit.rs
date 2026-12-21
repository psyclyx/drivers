//! Register ordering and surprise removal on every access boundary.
use gs_tmu::{
    Error,
    irq::{Layout, Monitor, ZUMA},
};
use gs_tmu_model::{Block, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Block>, Result<(), Error>) {
    let s = Sim::new(Block::new(ModelConfig::new(Layout::Zuma)), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let monitor = Monitor::new(m, Layout::Zuma);
        assert_eq!(monitor.pending(0xffff)?.bits, 0);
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
    assert_eq!(audit::fences(&trace, ZUMA).count(), 0);
    assert_eq!(audit::sync(&trace, ZUMA).count(), 0);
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
