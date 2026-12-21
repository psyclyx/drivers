//! MMIO controls publish no DMA. Check surprise removal through the
//! complete USB and DP start sequences, training, wake and shutdown.
mod common;
use common::{ROUTE, S, config, world};
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use qmp_usbdp::{Controller, Error, Level, Rate, Result, Wake, regs};
use qmp_usbdp_model::resources;

async fn run(s: &S, mmio: impl Mmio) -> Result<()> {
    let mut phy = Controller::new(mmio, config())?;
    let mut set = resources(s);
    let result = async {
        phy.start(s, &mut set, ROUTE).await?;
        assert!(phy.usb_ready()?);
        phy.calibrate_aux()?;
        phy.start_dp(s, &mut set, Rate::Hbr2, &[Level::default(); 2])
            .await?;
        phy.train(&[Level { swing: 2, pre: 1 }; 2])?;
        phy.stop_dp(s, &mut set).await?;
        phy.suspend(s, &mut set, Wake::SuperSpeed).await?;
        s.with_device(|m, _| m.wake(true));
        phy.resume(s, &mut set).await?;
        Ok(())
    }
    .await;
    phy.stop(s, &mut set).await?;
    result
}

#[test]
fn clean_audit() {
    let (s, _) = world();
    s.run(run(&s, s.mmio())).unwrap();
    let records = s.records();
    assert!(audit::fences(&records, regs::QMP).next().is_none());
    assert!(audit::sync(&records, regs::QMP).next().is_none());
    s.with_device(|m, _| {
        assert_eq!(m.violations(), 0);
        assert_eq!(m.votes(), []);
        assert_eq!(m.clocks(), None);
    });
}

#[test]
fn surprise_removal_at_every_access() {
    let check = |k| {
        let (s, _) = world();
        let remove = Removal::after(k);
        let mmio = Faulty::new(s.mmio(), &remove);
        let result = s.run_within(ms(15), run(&s, mmio)).expect("bounded");
        if remove.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| {
            assert_eq!(m.votes(), []);
            assert_eq!(m.clocks(), None);
        });
        remove.accesses()
    };
    let n = check(u64::MAX);
    assert!(n > 120);
    for k in 0..=n {
        check(k);
    }
}
