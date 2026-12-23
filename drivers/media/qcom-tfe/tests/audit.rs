//! Real register path, audit and removal after every access.
mod common;
use common::{arena, cfg, produce, raw, world};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_tfe::{Controller, Error, Result, regs::TFE};
use qcom_tfe::{Layout, Paths, Port};
use qcom_tfe_model::TfeModel;
use sim::DMA_BASE;
use sim::Sim;
async fn path<M: Mmio>(s: &Sim<TfeModel>, m: M) -> Result<()> {
    let mut c = Controller::new(m, arena(s, &cfg()), cfg())?;
    c.start(s).await?;
    c.tune(&[[0x2660, 3], [0x2c60, 7]])?;
    let first = c.submit(s, Paths::CAMIF | Paths::RDI0)?;
    let second = c.submit(s, Paths::RDI0)?;
    produce(s);
    raw(s, 21);
    c.wait(s, first).await?;
    c.read(s, first, Port::Full, 0, &mut [0; 10])?;
    c.read(s, first, Port::Histogram, 0, &mut [0; 32])?;
    c.plane(s, first, Port::Rdi0)?;
    c.release(first)?;
    raw(s, 49);
    c.wait(s, second).await?;
    c.read(s, second, Port::Rdi0, 0, &mut [0; 32])?;
    c.release(second)?;
    c.metrics()?;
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
        assert_eq!(audit::fences(&t, TFE).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, TFE).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 195);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_tfe removal sweep over {count} accesses");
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
    let t = {
        let s = world();
        let mut c = Controller::new(s.mmio(), arena(&s, &cfg()), cfg()).unwrap();
        s.run(c.start(&s)).unwrap();
        let t = c.submit(&s, Paths::CAMIF).unwrap();
        s.run(c.stop(&s)).unwrap();
        t
    };
    let mut c = Controller::new(
        ZeroMmio,
        hw::dma::HostDma::new([0u8; 4 * Layout::GRAIN], DMA_BASE),
        cfg(),
    )
    .unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.wait(&h, t)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_tfe future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
