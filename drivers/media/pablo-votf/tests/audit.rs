//! Real register path, audit and removal after every access.
use hw::{Mmio, time::ms};
use pablo_votf::{Controller, Error, Result, regs::VOTF};
use probe::{Faulty, Removal, audit};
use sim::Sim;
mod common;
use common::*;
use hw::Window;
use pablo_votf::regs::APERTURE;
use pablo_votf_model::{Fault, Model};

async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let windows = core::array::from_fn(|i| Window::new(&m, i * APERTURE));
    let mut c = Controller::new(windows, cfg())?;
    c.start(s).await?;
    c.connect(s, BASIC)?;
    c.status(s, ROUTE)?;
    s.with_device(|dev, _| dev.inject(Fault::Mutual(ROUTE)));
    c.reject_waiting(s, ROUTE)?;
    c.disconnect(s, ROUTE).await?;
    c.reserve_hwfc(s, B, 4, true)?;
    c.reset_core(s).await?;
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
        assert_eq!(audit::fences(&t, VOTF).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, VOTF).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 260);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("pablo_votf removal sweep over {count} accesses");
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
    let mut c = Controller::new([ZeroMmio, ZeroMmio], cfg()).unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.disconnect(&h, ROUTE)),
        measured(c.reset_core(&h)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("pablo_votf future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
