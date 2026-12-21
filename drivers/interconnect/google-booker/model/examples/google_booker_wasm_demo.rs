//! Recover a cache ECC report through the register service.
use google_booker::{Controller, Detail, Domain, Interrupt, Irq, Line, report::ArrayCause};
use google_booker_model::{CONFIG, Conduit, Model, RESOURCES};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut fw = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(RESOURCES, CONFIG).unwrap();
    c.start(&s, &mut fw).unwrap();
    let irq = Interrupt {
        domain: Domain::NonSecure,
        line: Line::Error,
    };
    s.with_device(|d, _| {
        assert!(d.signal(3, irq, 0xc500_0000, 0x1234_5000, 1 << 48 | 7 << 32 | 1));
    });
    let bank = c.irq_handle().unwrap();
    let mut bits = bank.pending(&mut fw, irq).unwrap();
    let Some(Irq::Captured(record, Ok(()))) = bank.take_irq(&mut fw, &mut bits).unwrap() else {
        panic!()
    };
    let Some(Detail::Hnf(h)) = record.detail() else {
        panic!()
    };
    assert_eq!(h.cause, ArrayCause::Single);
    println!(
        "node {} corrected {} errors in set {}",
        record.node.id, h.corrected, h.set
    );
    assert!(!s.irq_asserted());
    c.stop(&s, &mut fw).unwrap();
}
