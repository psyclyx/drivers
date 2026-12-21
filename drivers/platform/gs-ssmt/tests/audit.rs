//! Register audit and surprise removal at every lifecycle access.
use gs_ssmt::{Config, Controller, Error, Mode, Policy, Result, Rule, Setting, prefix, regs};
use gs_ssmt_model::{Model, ModelConfig};
use hw::{Mmio, NopHal};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn exercise(m: impl Mmio) -> Result<()> {
    let h = NopHal::new();
    let mut c = Controller::<_, 8>::new(m, Config::full(prefix(8), prefix(8), 1 << 7))?;
    let p = Policy {
        read_vid: Setting::Fixed(4),
        write_vid: Setting::Fixed(4),
        axcache: Setting::Fixed(14),
        read_allocate: Setting::Pass,
        write_allocate: Setting::Pass,
        ..Policy::partition(Setting::Fixed(7))
    };
    c.start(&h, &[Rule::new(0x81, p)])?;
    c.context(&h, 7, true)?;
    c.patch(&h, &[Rule::new(6, Policy::client_allocation())])?;
    c.replace(&h, &[Rule::new(0x42, p)])?;
    c.stop(&h)
}
fn run(k: u64) -> u64 {
    let s = Sim::new(
        Model::new(ModelConfig {
            mode: Mode::Client,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let plan = Removal::after(k);
    let result = exercise(Faulty::new(s.mmio(), &plan));
    if k == u64::MAX {
        result.unwrap();
        let events = s.records();
        assert_eq!(audit::fences(&events, regs::SSMT).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&events, regs::SSMT).collect::<Vec<_>>(), []);
        assert_eq!(s.with_device(|m, _| m.rejected()), None);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone, "{k}"),
        }
    }
    plan.accesses()
}
#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 80);
}
#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("SSMT removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
