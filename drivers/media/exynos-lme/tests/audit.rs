//! Real register path, audit and removal after every access.
use exynos_lme::{Controller, Error, Result, regs::LME};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;
mod common;
use common::*;
use exynos_lme_model::{Model, Power};

async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let mut power = Power::default();
    let mut c = Controller::new(m, cfg(), buffers(s))?;
    c.start(s, &mut power).await?;
    c.submit(s, basic())?;
    c.wait(s).await?;
    c.recover(s, &mut power).await?;
    c.stop(s, &mut power).await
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
        assert_eq!(audit::fences(&t, LME).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, LME).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 130);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos_lme removal sweep over {count} accesses");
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
    let areas = core::array::from_fn::<_, 6, _>(|i| {
        hw::dma::HostDma::new([0; 256], hw::BusAddr(0x4000 + 256 * i as u64))
    });
    let mut c = Controller::new(ZeroMmio, cfg(), areas).unwrap();
    let mut p = Power::default();
    let sizes = [
        measured(c.start(&h, &mut p)),
        measured(c.wait(&h)),
        measured(c.recover(&h, &mut p)),
        measured(c.stop(&h, &mut p)),
        measured(c.isolated(&h, &mut p)),
    ];
    eprintln!("exynos_lme future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
