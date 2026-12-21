//! Audit every control path, including surprise removal during wake.
mod common;
use common::{S, config, world};
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use qusb2::{Controller, Error, Inputs, Line, Result, Role, Trim, regs};
use qusb2_model::{Fault, resources};

async fn lifecycle(s: &S, mmio: impl Mmio) -> Result<()> {
    let mut phy = Controller::new(mmio, config())?;
    let mut set = resources(s);
    let inputs = Inputs {
        trim: Trim::from_efuse(0x9876, 8, 3),
        bandgap_bypass: true,
        eud_enabled: false,
    };
    phy.enable_dpdm(s, &mut set, inputs).await?;
    phy.drive_dp_pulse(s, &mut set, inputs).await?;
    for role in [Role::Host, Role::Device] {
        phy.start(s, &mut set, role, inputs).await?;
        let ready = phy.ready();
        if ready.is_err() {
            phy.stop(s, &mut set).await?;
        }
        assert!(ready?);
        phy.suspend(s, &mut set, Line::LowSpeed).await?;
        s.with_device(|m, _| m.inject(Fault::LoseLock));
        phy.resume(s, &mut set).await?;
        phy.stop(s, &mut set).await?;
    }
    Ok(())
}

#[test]
fn clean_audit() {
    let (s, _) = world();
    s.run(lifecycle(&s, s.mmio())).unwrap();
    let records = s.records();
    assert!(audit::fences(&records, regs::QUSB2).next().is_none());
    assert!(audit::sync(&records, regs::QUSB2).next().is_none());
    s.with_device(|m, _| {
        assert_eq!(m.votes(), []);
        assert_eq!(m.violations(), 0);
    });
}

#[test]
fn removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let remove = Removal::after(k);
        let mmio = Faulty::new(s.mmio(), &remove);
        let result = s.run_within(ms(250), lifecycle(&s, mmio)).expect("bounded");
        if remove.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| assert_eq!(m.votes(), []));
        remove.accesses()
    };
    let n = run(u64::MAX);
    assert!(n > 70);
    for k in 0..=n {
        run(k);
    }
}
