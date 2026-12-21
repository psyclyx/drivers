//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;
use common::{LEN, fast, partitions};
use hw::DmaBuffer;
use qcom_smem::{Controller, Error, Target, regs::TCSR};
use qcom_smem_model::Model;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m, s.alloc(LEN, 4096), fast())?;
            partitions(&s);
            c.start(&s).await?;
            let host = Target::Remote(2);
            let item = c.ensure(&s, host, 478, 32).await?;
            {
                let mut bytes = c.view(item)?;
                bytes.write_u32_le(0, 0xc0de);
                bytes.sync_for_device(0, 4);
            }
            assert_eq!(c.get(&s, host, 478).await?, Some(item));
            c.allocate(&s, Target::Global, 246, 19).await?;
            c.stop(&s);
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
    assert_eq!(audit::fences(&trace, TCSR).count(), 0);
    assert_eq!(audit::sync(&trace, TCSR).count(), 0);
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
