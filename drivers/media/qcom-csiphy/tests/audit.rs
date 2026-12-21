//! Real register path, audit and removal after every access.
mod common;
use common::{cfg, source, world};
use csi2::Phy;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_csiphy::{Config, Controller, Error, Result, regs::CSIPHY};
use qcom_csiphy_model::{Fault as Injection, PhyModel};
use sim::Sim;

async fn path<M: Mmio>(s: &Sim<PhyModel>, m: M) -> Result<()> {
    let mut c = Controller::new(m, cfg())?;
    c.start(s).await?;
    s.with_device(|d, _| {
        d.inject(Injection::Signal {
            bank: 4,
            bits: 0x21,
        });
    });
    c.poll()?;
    c.set_active(s, 5).await?;
    c.stop(s).await?;
    let mut d = Controller::new(
        c.into_inner(),
        Config::new(source(Phy::Dphy, &[1, 0, 3, 2], 1_600_000_000, 14)),
    )?;
    d.start(s).await?;
    d.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, CSIPHY).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CSIPHY).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 250);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_csiphy removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, cfg()).unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.set_active(&h, 3)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_csiphy future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
