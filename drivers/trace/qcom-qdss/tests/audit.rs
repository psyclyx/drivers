//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use qcom_qdss::{Block, Controller, Error, Usb, regs::MAP};
use qcom_qdss_model::{Fault, Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut c = Controller::new(m, ModelConfig::default().features)?;
        c.start(&s)?;
        c.events(&s, 0, u32::MAX)?;
        c.events(&s, 3, 0x42)?;
        c.counter(&s, 4096)?;
        c.usb(&s, Some(Usb::new(Block::B512)))?;
        c.timestamp(&s)?;
        c.usb(
            &s,
            Some(Usb {
                block: Block::B512,
                period: Some(0xffff),
            }),
        )?;
        c.suspend(&s)?;
        s.with_device(|m, _| m.inject(Fault::PowerLoss));
        c.resume(&s)?;
        c.usb(&s, None)?;
        c.counter(&s, 0)?;
        c.connect(
            &s,
            coresight::Position {
                offset: 12,
                capacity: 262_144,
            },
            qcom_qdss::stream::Config::LINUX,
        )?;
        c.reader()?.on_irq(1);
        c.disconnect(&s)?;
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
