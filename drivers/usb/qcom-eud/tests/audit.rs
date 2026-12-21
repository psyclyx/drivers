//! All local edges under removal, plus protected firmware loss.
mod common;
use common::{PROTECTED, S, clean, protected};
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use qcom_eud::{Controller, Error, Result, Route, regs};
use qcom_eud_model::{Fault, Monitor, clock};

async fn exercise(s: &S, m: impl Mmio) -> Result<()> {
    let mut c = Controller::new(m, PROTECTED)?;
    let mut clk = clock(s);
    let mut scm = Monitor(s);
    let r = async {
        c.start(s, &mut scm, &mut clk).await?;
        s.with_device(|d, _| d.signal(Some(false), Some(false), true));
        c.on_irq(c.take_irq()?)?;
        c.service(s).await?;
        c.suspend(s, &mut clk).await?;
        s.with_device(|d, _| d.signal(Some(true), Some(true), false));
        c.resume(s, &mut clk).await?;
        c.on_irq(c.take_irq()?)?;
        c.release(s, &mut scm).await?;
        assert_eq!(c.route(), Some(Route::Usb));
        c.stop(s, &mut clk).await
    }
    .await;
    if r.is_err() {
        c.after_isolation(s, &mut clk).await?;
    }
    r
}
#[test]
fn local_and_monitor_order() {
    let (s, _) = protected();
    s.run(exercise(&s, s.mmio())).unwrap();
    let records = s.records();
    assert!(audit::fences(&records, regs::EUD).next().is_none());
    assert!(audit::sync(&records, regs::EUD).next().is_none());
    clean(&s);
}
#[test]
fn every_local_access() {
    let run = |n| {
        let (s, _) = protected();
        let removal = Removal::after(n);
        let m = Faulty::new(s.mmio(), &removal);
        let result = s.run_within(ms(5), exercise(&s, m)).expect("bounded");
        if removal.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "n={n}");
        } else {
            result.unwrap();
        }
        s.with_device(|d, _| assert_eq!(d.votes().last(), Some(&false)));
        removal.accesses()
    };
    let n = run(u64::MAX);
    println!("EUD local accesses {n}");
    assert!(n > 30);
    for k in 0..=n {
        run(k);
    }
}
#[test]
fn every_protected_call() {
    for k in 1..=5 {
        let (s, _) = protected();
        s.with_device(|m, _| m.inject(Fault::Remove(k)));
        assert_eq!(
            s.run_within(ms(5), exercise(&s, s.mmio())),
            Some(Err(Error::Gone))
        );
        s.with_device(|m, _| {
            assert_eq!(m.calls().len(), k);
            assert_eq!(m.votes().last(), Some(&false));
        });
    }
}
