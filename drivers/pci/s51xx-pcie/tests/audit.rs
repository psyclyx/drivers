//! Shared configuration and MMIO removal sweep.
mod common;
use common::*;
use hw::{Mmio, PciConfig, time::ms};
use probe::{Faulty, FaultyConfig, Record, Removal, audit};
use s51xx_pcie::{Controller, Error, Restore, Result, regs::REGISTERS};
use s51xx_pcie_model::ModelConfig;

async fn exercise(s: &World, m: &impl Mmio, c: &impl PciConfig) -> Result<()> {
    let mut d = Controller::new(m, ModelConfig::default().driver())?;
    d.start(s, c).await?;
    d.send(s, c, 2).await?;
    let mut power = async |to| s.with_device(|dev, _| dev.power(to));
    d.suspend(s, c, &mut power).await?;
    d.resume(s, c, Restore::Runtime, &mut power).await?;
    d.ring(s, c, 7)?;
    d.stop(s, c)
}
#[test]
fn registers_and_dma_ordering() {
    let (s, _, p) = world();
    s.run(exercise(&s, &s.mmio(), &p)).unwrap();
    let trace: Vec<_> = s.records().into_iter().map(|r| r.record).collect();
    for &r in &trace {
        if let Record::Mmio(io) = r {
            assert!(hw::regmap::lookup(REGISTERS, io.offset).is_some());
        }
    }
    assert_eq!(audit::fences(&trace, REGISTERS).next(), None);
    assert_eq!(audit::sync(&trace, REGISTERS).next(), None);
    check(&s, &[2, 7]);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _, p) = world();
        p.write32(4, 0);
        let removal = Removal::after(k);
        let m = Faulty::new(s.mmio(), &removal);
        let c = FaultyConfig::new(p, &removal);
        let result = s.run_within(ms(2), exercise(&s, &m, &c)).expect("bounded");
        if removal.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone), "access {k}");
        } else {
            result.unwrap();
        }
        removal.accesses()
    };
    let accesses = run(u64::MAX);
    println!("{accesses} PCI and BAR accesses");
    assert!(accesses > 200);
    for k in 0..=accesses {
        run(k);
    }
}
