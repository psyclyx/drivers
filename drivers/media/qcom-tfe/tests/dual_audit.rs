//! Exercise both windows under one removal schedule and DMA audit.
mod common;
use common::dual::*;
use hw::{Mmio, Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_tfe::{
    Error, Port, Result, Sampling,
    dual::{Controller, Side},
    regs::TFE,
};
use qcom_tfe_model::{SIZE, dual::Model};
use sim::Sim;

async fn path(s: &Sim<Model>, m: impl Mmio) -> Result<()> {
    let cfg = pair(Sampling::EVERY);
    let mut c = Controller::new(
        Window::new(&m, 0),
        Window::new(&m, SIZE),
        arena(s, &cfg),
        &cfg,
    )?;
    c.start(s).await?;
    c.tune([&[[0x2660, 1]], &[[0x2c60, 2]]])?;
    let f = c.submit(s)?;
    deliver(s);
    c.wait(s, f).await?;
    c.read(s, f, Port::Awb, Side::Right, 0, &mut [0; 16])?;
    c.plane(s, f, Port::Full, Side::Left)?;
    c.view(s, f, Port::RawDump, Side::Right)?;
    c.release(f)?;
    c.metrics(Side::Left)?;
    c.metrics(Side::Right)?;
    c.recover(s).await?;
    c.stop(s).await
}

fn run(k: u64) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let m = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(20), path(&s, m))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, TFE).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, TFE).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal at {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}
#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 350);
}
#[test]
fn surprise_removal() {
    let n = run(u64::MAX);
    eprintln!("qcom_tfe dual removal sweep over {n} accesses");
    for k in 0..=n {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let f = {
        let s = world();
        let mut c = bring_up(&s);
        let f = c.submit(&s).unwrap();
        s.run(c.stop(&s)).unwrap();
        f
    };
    let cfg = pair(Sampling::EVERY);
    let d = HostDma::new(vec![0u8; cfg.layout().unwrap().bytes()], sim::DMA_BASE);
    let mut c = Controller::new(ZeroMmio, ZeroMmio, d, &cfg).unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.wait(&h, f)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_tfe dual future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
