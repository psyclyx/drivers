//! Accelerator power budgets reach KCI before work is accepted.
mod common;
use common::{setup, stop, world};
use gcip::kci::Opcode;
use gcip_mailbox_model::{Faults, Operation};
use google_gxp::{Boot, Error, Fault, State};
use google_gxp_model::fixture::Files;
use gs_cooling::gcip::{Controller, Point, Table, Vote};
use hw::ByteSource;

#[test]
fn cooling_is_staged_while_off_and_replayed_after_restart() {
    let s = world();
    let (mut c, mut p) = setup(&s);
    let rows = [
        Point {
            khz: 1_000_000,
            mw: 80,
        },
        Point {
            khz: 500_000,
            mw: 40,
        },
        Point {
            khz: 250_000,
            mw: 25,
        },
    ];
    let mut votes = Controller::new(Table::new(&rows).unwrap());
    s.run(votes.apply(
        &mut async |r| c.throttle(&s, &mut p.power, r).await,
        Vote::Ceiling(750_000),
    ))
    .unwrap();
    assert_eq!(c.cooling_limit(), Some(500_000));
    assert!(p.power.idle());
    let files = Files::new(3);
    let images = files.parse().unwrap();
    let boot = Boot::new(&images);
    s.run(c.start(&s, &mut p.services(), &boot)).unwrap();
    s.run(votes.apply(
        &mut async |r| c.throttle(&s, &mut p.power, r).await,
        Vote::Budget(30),
    ))
    .unwrap();
    assert_eq!(c.cooling_limit(), Some(250_000));
    s.run(c.stop(&s, &mut p.services())).unwrap();
    s.run(c.start(&s, &mut p.services(), &boot)).unwrap();
    let rates = s.with_device(|m, _| {
        m.control
            .commands()
            .iter()
            .filter(|e| e.operation == Operation::Control(Opcode::Throttling))
            .map(|e| e.raw.u32_at(28))
            .collect::<Vec<_>>()
    });
    assert_eq!(rates, [500_000, 250_000, 250_000]);
    stop(&s, &mut c, &mut p);
}

#[test]
fn refused_rate_does_not_replace_the_accepted_limit() {
    let s = world();
    let (mut c, mut p) = common::bring_up(&s);
    s.run(c.throttle(&s, &mut p.power, 650_000)).unwrap();
    s.with_device(|m, _| {
        m.control.inject(Faults {
            reject: Some((Opcode::Throttling, 7)),
            ..Faults::default()
        });
    });
    assert_eq!(
        s.run(c.throttle(&s, &mut p.power, 0)),
        Err(Error::Device(Fault::Status(7)))
    );
    assert_eq!(c.cooling_limit(), Some(650_000));
    assert_eq!(c.state(), State::Running);
    s.run(c.throttle(&s, &mut p.power, 0)).unwrap();
    assert_eq!(c.cooling_limit(), Some(0));
    stop(&s, &mut c, &mut p);
}
