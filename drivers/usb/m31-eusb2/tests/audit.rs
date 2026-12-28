//! Access audit and surprise removal at every register access.
mod common;
use common::{S, bounded, config, world};
use hw::Mmio;
use m31_eusb2::{Controller, Error, Result, Role, regs};
use m31_eusb2_model::resources;
use probe::{
    audit,
    fault::{Faulty, Removal},
};

async fn lifecycle(s: &S, mmio: impl Mmio) -> Result<()> {
    let mut phy = Controller::new(mmio, config())?;
    let mut set = resources(s);
    for role in [Role::Device, Role::Host] {
        phy.start(s, &mut set, role, false).await?;
        phy.suspend(s, &mut set).await?;
        phy.resume(s, &mut set).await?;
        phy.disconnect(s, &mut set, false).await?;
    }
    Ok(())
}

#[test]
fn clean_audit() {
    let (s, _) = world();
    bounded(&s, lifecycle(&s, s.mmio())).unwrap();
    let records = s.records();
    assert!(audit::fences(&records, regs::M31).next().is_none());
    assert!(audit::sync(&records, regs::M31).next().is_none());
    common::clean(&s);
}

#[test]
fn removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let remove = Removal::after(k);
        let result = bounded(&s, lifecycle(&s, Faulty::new(s.mmio(), &remove)));
        if remove.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| assert_eq!(m.held(), []));
        remove.accesses()
    };
    let accesses = run(u64::MAX);
    println!("accesses {accesses}");
    assert!(accesses > 100);
    for k in 0..=accesses {
        run(k);
    }
}
