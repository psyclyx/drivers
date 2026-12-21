//! Audit the joint decoder lifecycle across both MMIO windows.
mod common;
use common::{SPLIT, frame, id, pair, source};
use hw::{Mmio, Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_csid::{Error, Halt, Mark, Result, dual::Controller, regs::CSID};
use qcom_csid_model::{SIZE, dual::Model};
use sim::Sim;

async fn path(s: &Sim<Model>, m: impl Mmio) -> Result<()> {
    let regs = [0, SIZE].map(|offset| Window::new(&m, offset));
    let mut c = Controller::new(regs, &source(), id(), SPLIT)?;
    c.start(s).await?;
    drop(s.with_device(|m, _| m.frame(frame())));
    c.poll(s)?;
    c.timestamp(s, Mark::Sof).await?;
    c.counters(s)?;
    c.halt(s, Halt::Boundary).await?;
    c.resume(s)?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = pair();
    let plan = Removal::after(k);
    let m = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, m))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, CSID).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, CSID).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 200);
}
#[test]
fn surprise_removal() {
    let n = run(u64::MAX);
    eprintln!("qcom_csid dual removal sweep over {n} accesses");
    for k in 0..=n {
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
    let mut c = Controller::new([ZeroMmio, ZeroMmio], &source(), id(), SPLIT).unwrap();
    let sizes = [
        measured(c.configure(&h)),
        measured(c.start(&h)),
        measured(c.halt(&h, Halt::Boundary)),
        measured(c.timestamp(&h, Mark::Sof)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_csid dual future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
