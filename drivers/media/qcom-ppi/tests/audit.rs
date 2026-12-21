//! Real register path, audit and removal after every access.
use csi2::{Lanes, Phy};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_ppi::Config;
use qcom_ppi::{Controller, Error, Result, regs::PPI};
use qcom_ppi_model::{ModelConfig, PpiModel};
use sim::DMA_BASE;
use sim::Sim;
fn cfg() -> Config {
    Config::new(Lanes::new(Phy::Cphy, &[1, 0]).unwrap())
}
fn world() -> Sim<PpiModel> {
    Sim::new(PpiModel::new(ModelConfig::default()), DMA_BASE)
}

async fn path<M: Mmio>(s: &Sim<PpiModel>, m: M) -> Result<()> {
    let mut c = Controller::new(m, cfg())?;
    c.start(s).await?;
    c.acquire(s).await?;
    c.poll(s)?;
    c.release(s).await?;
    c.recover(s).await?;
    c.stop(s).await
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
        assert_eq!(audit::fences(&t, PPI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, PPI).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 32);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_ppi removal sweep over {count} accesses");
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
        measured(c.acquire(&h)),
        measured(c.recover(&h)),
        measured(c.release(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_ppi future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
