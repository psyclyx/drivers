//! Cancellation before and after each resource operation.
mod common;
use common::world;
use hw::time::ms;
use qusb2::{Inputs, Line, Resource, Role, State};
use qusb2_model::resources;
use sim::Interruption;

fn exercise(nth: usize) -> usize {
    let (s, mut c) = world();
    let mut cut = Interruption::new(nth);
    let mut op = async |resource, enable| {
        cut.around(|| {
            s.with_device(|m, cx| {
                let held = if resource == Resource::PhyReset {
                    m.reset_asserted()
                } else {
                    m.votes().contains(&resource)
                };
                held == enable || m.resource(cx.now(), resource, enable)
            })
        })
        .await
    };
    let outcome = s.run_within(ms(300), async {
        c.enable_dpdm(&s, &mut op, Inputs::default()).await?;
        c.drive_dp_pulse(&s, &mut op, Inputs::default()).await?;
        c.start(&s, &mut op, Role::Device, Inputs::default())
            .await?;
        c.suspend(&s, &mut op, Line::FullOrHighSpeed).await?;
        c.resume(&s, &mut op).await?;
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
        assert!(!m.reset_asserted());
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
fn reset_hold_survives_cancellation_and_suspended_removal_has_no_io() {
    let (s, mut phy) = world();
    let mut op = resources(&s);
    let input = Inputs::default();
    assert!(
        s.run_within(hw::time::us(1), phy.start(&s, &mut op, Role::Device, input))
            .is_none()
    );
    s.with_device(|m, _| assert!(m.reset_asserted()));
    s.run(phy.stop(&s, &mut op)).unwrap();
    s.run(phy.start(&s, &mut op, Role::Device, input)).unwrap();
    s.run(phy.suspend(&s, &mut op, Line::LowSpeed)).unwrap();
    s.with_device(|m, _| m.vanish());
    let before = s.trace();
    s.run(phy.release_removed(&s, &mut op)).unwrap();
    assert_eq!(s.trace(), before);
    s.with_device(|m, _| {
        assert_eq!(m.votes(), []);
        assert_eq!(m.violations(), 0);
    });
}
