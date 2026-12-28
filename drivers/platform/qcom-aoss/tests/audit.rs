//! Ordering, removal at every access and `Send`.
use hw::{Kind, NopHal, testing::ZeroMmio};
use probe::{Faulty, Removal, audit};
use qcom_aoss::Error;
use qcom_aoss_model::{Model, ModelConfig, controller};
use rpmh::aoss::Aoss;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(hw::time::s(20), async {
            let mut c = controller(&m, &s).map_err(|e| e.kind())?;
            let rest = async {
                c.start(&s).await?;
                c.send(&s, b"{class: ddr, action: freqsync}").await?;
                c.stop(&s)
            };
            rest.await.map_err(|e: Error| e.kind())
        })
        .expect("stalled");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let full = Removal::after(u64::MAX);
    let (s, r) = run(&full);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &[]).count(), 0);
    assert_eq!(audit::sync(&trace, &[]).count(), 0);
    s.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
    println!("{} accesses", full.accesses());
    sim::sweep(full.accesses(), |k| {
        let plan = Removal::after(k);
        match run(&plan).1 {
            // Nobody can notice that the last doorbell went nowhere.
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {k}"),
            r => assert_eq!(r, Err(Kind::Gone), "at {k}"),
        }
    });
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut c = controller(ZeroMmio, &h).unwrap();
    println!("controller {}", size_of_val(&c));
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    let f = c.send(&h, b"a");
    hw::testing::assert_send(&f);
    println!("send {}", size_of_val(&f));
}
