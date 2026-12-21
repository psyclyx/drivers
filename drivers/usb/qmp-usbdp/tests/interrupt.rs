//! Cancellation before and after each resource operation.
mod common;
use common::{ROUTE, world};
use hw::time::ms;
use qmp_usbdp::{Level, Rate, Resource, State, Wake};
use qmp_usbdp_model::resources;
use sim::Interruption;

fn exercise(nth: usize) -> usize {
    let (s, mut c) = world();
    let mut cut = Interruption::new(nth);
    let mut op = async |resource, enable| {
        cut.around(|| {
            s.with_device(|m, _| m.held(resource) == enable || m.resource(resource, enable))
        })
        .await
    };
    let outcome = s.run_within(ms(25), async {
        c.start(&s, &mut op, ROUTE).await?;
        c.suspend(&s, &mut op, Wake::SuperSpeed).await?;
        c.resume(&s, &mut op).await?;
        c.start_dp(&s, &mut op, Rate::Hbr2, &[Level::default(); 2])
            .await?;
        c.stop_dp(&s, &mut op).await?;
        c.stop(&s, &mut op).await
    });
    if let Some(r) = outcome {
        assert_eq!(nth, 0);
        r.unwrap();
    } else {
        s.run(c.stop(&s, &mut op)).unwrap();
    }
    assert_eq!(cut.hit(), nth != 0);
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| {
        assert_eq!(m.votes(), [], "boundary {nth}");
        assert!(!m.held(Resource::GlobalReset) && !m.held(Resource::UsbReset));
        assert!(m.clocks().is_none());
        assert_eq!(m.violations(), 0, "boundary {nth}");
    });
    cut.count()
}

#[test]
fn interrupted_provider_calls_reconcile_before_mmio() {
    let count = exercise(0);
    assert!(count >= 40);
    println!("resource boundaries {count}");
    for nth in 1..=count {
        exercise(nth);
    }
}

#[test]
fn concurrent_usb_and_dp_removal_with_suspended_usb_has_no_io() {
    let (s, mut phy) = world();
    let mut op = resources(&s);
    s.run(phy.start(&s, &mut op, ROUTE)).unwrap();
    s.run(phy.start_dp(&s, &mut op, Rate::Hbr2, &[Level::default(); 2]))
        .unwrap();
    s.run(phy.suspend(&s, &mut op, Wake::SuperSpeed)).unwrap();
    s.with_device(|m, _| m.vanish());
    let before = s.trace();
    s.run(phy.release_removed(&s, &mut op)).unwrap();
    assert_eq!(s.trace(), before);
    s.with_device(|m, _| {
        assert_eq!(m.votes(), []);
        assert!(m.clocks().is_none());
        assert_eq!(m.violations(), 0);
    });
}
