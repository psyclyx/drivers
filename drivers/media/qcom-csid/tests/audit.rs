//! Real register path, audit and removal after every access.
mod common;
use common::{cfg, frame, world};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_csid::{Controller, Error, Result, regs::CSID};
use qcom_csid::{Halt, Mark, Path, Paths};
use qcom_csid_model::CsidModel;
use sim::Sim;
async fn path<M: Mmio>(s: &Sim<CsidModel>, m: M) -> Result<()> {
    let mut c = Controller::new(m, cfg())?;
    c.start(s).await?;
    drop(s.with_device(|d, _| d.frame(frame())));
    c.poll(s)?;
    c.timestamp(s, Path::Ipp, Mark::Sof).await?;
    c.byte_counts(s, Path::Rdi0)?;
    c.counters(s)?;
    c.halt(s, Paths::RDI0 | Paths::IPP, Halt::Boundary).await?;
    c.reset_path(s, Path::Rdi0).await?;
    c.resume(s, Paths::RDI0)?;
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
        assert_eq!(audit::fences(&t, CSID).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CSID).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 175);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_csid removal sweep over {count} accesses");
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
        measured(c.configure(&h)),
        measured(c.start(&h)),
        measured(c.halt(&h, Paths::IPP, Halt::Boundary)),
        measured(c.reset_path(&h, Path::Rdi0)),
        measured(c.timestamp(&h, Path::Rdi0, Mark::Sof)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_csid future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
