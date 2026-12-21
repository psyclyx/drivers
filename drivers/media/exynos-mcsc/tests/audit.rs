//! Real register path, audit and removal after every access.
use exynos_mcsc::{Controller, Error, Result};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;
mod common;
use common::*;
use exynos_mcsc::regs;
use exynos_mcsc_model::Model;
use pablo_cmdq::regs::COMMON;

async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let mut direct = Controller::new(&m, cfg(), allocate::<2>(s, 6144), None)?;
    direct.start(s).await?;
    let detail = exynos_mcsc::Detail::new([16, 16], [32, 32]).unwrap();
    let input = exynos_mcsc::Input::recompose(detail, blit::Address::base(1), 1024);
    direct.submit(s, exynos_mcsc::Job { input, ..job() })?;
    s.with_device(|m, _| {
        m.feed_with_lines(
            16,
            16,
            &[blit_model::Sample::from_bytes([17, 128, 128, 255]); 256],
            32,
        )
        .unwrap();
    });
    direct.wait(s).await?;
    direct.stop(s).await?;
    let mut c = Controller::new(
        m,
        cfg(),
        allocate::<2>(s, 6144),
        Some(arena(s, regs::LOADER_BYTES)),
    )?;
    c.start(s).await?;
    c.submit(s, job())?;
    c.wait(s).await?;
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
        assert_eq!(audit::fences(&t, COMMON).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, COMMON).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 180);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos_mcsc removal sweep over {count} accesses");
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
    let storage = core::array::from_fn::<_, 2, _>(|n| {
        hw::dma::HostDma::new([0; 64], hw::BusAddr(0x1000 + 64 * n as u64))
    });
    let mut c = Controller::new(ZeroMmio, cfg(), storage, None).unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.wait(&h)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("exynos_mcsc future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
