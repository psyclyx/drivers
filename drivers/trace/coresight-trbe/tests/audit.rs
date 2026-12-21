//! Register ordering and surprise removal on every access boundary.
use arm_sysreg_model::{MAP, Port};
use coresight_trbe::{Controller, Error, Page, Window};
use coresight_trbe_model::Model;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let va = 0xffff_8000_1040_0000;
        let buf = s.alloc(4096, 4096);
        s.with_device(|m, _| m.map(va, &buf));
        let mut c = Controller::new(Port(m), buf, va, Page::K4);
        c.start(&s, Window::whole(4096))?;
        s.with_device(|m, cx| m.emit(cx, &[0x80; 64]));
        let captured = c.freeze(&s)?;
        assert_eq!(captured.bytes, 64);
        let mut got = [0; 64];
        assert_eq!(c.read(0, &mut got)?, 64);
        assert_eq!(got, [0x80; 64]);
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
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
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
