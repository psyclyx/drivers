//! Ordering, removal at every access and `Send`.
use hw::{Kind, NopHal, testing::PresetMmio};
use probe::{Faulty, Removal, audit};
use qcom_pdc::{Config, Error, Trigger, regs::VERSION_3_2};
use qcom_pdc_model::{Model, controller, pcie};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, version: u32) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(version), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(hw::time::s(20), async {
            let mut c = controller(&m);
            let pin = Config::SM8850.pin(61).unwrap();
            c.start(&s)?;
            let _ = c.configure(pin, Trigger::Falling)?;
            c.enable(pin, true)?;
            c.restore(&s).await?;
            pcie(&m).configure(103, Trigger::Low, true)
        })
        .expect("stalled");
    (s, r)
}
#[test]
fn audit_and_removal() {
    for version in [0x3_0000, VERSION_3_2] {
        let full = Removal::after(u64::MAX);
        let (s, r) = run(&full, version);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, &[]).count(), 0);
        assert_eq!(audit::sync(&trace, &[]).count(), 0);
        println!("{} accesses", full.accesses());
        // The last access is a read, so every loss is noticed.
        sim::sweep(full.accesses(), |k| {
            let r = run(&Removal::after(k), version).1.map_err(|e| e.kind());
            assert_eq!(r, Err(Kind::Gone), "at {k}");
        });
    }
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut c = controller(PresetMmio(&[]));
    println!("controller {}", size_of_val(&c));
    let f = c.restore(&h);
    hw::testing::assert_send(&f);
    println!("restore {}", size_of_val(&f));
}
