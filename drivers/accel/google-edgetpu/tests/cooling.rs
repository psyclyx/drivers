//! Thermal requests across firmware handoff, status errors and cancellation.
mod common;
use common::{World, bring_up, setup, stop, world};
use gcip::kci::Opcode::{self, BusControl as Gate, Throttling as Limit};
use gcip_mailbox_model::{Faults, Operation};
use google_edgetpu::{Boot, Error, Fault, Policy, State};
use gs_cooling::gcip::{Controller, Point, Table, Vote};
use hw::{ByteSource, time::us};

fn history(sim: &World) -> Vec<(Opcode, u32)> {
    sim.with_device(|m, _| {
        m.control
            .commands()
            .iter()
            .filter_map(|entry| match entry.operation {
                Operation::Control(op @ (Opcode::BusControl | Opcode::Throttling)) => {
                    Some((op, entry.raw.u32_at(28)))
                }
                _ => None,
            })
            .collect()
    })
}

#[test]
fn cooling_replays_the_newest_limit_before_wake() {
    let sim = world();
    let (mut core, file, mut p) = setup(&sim);
    let table = [
        Point {
            khz: 900_000,
            mw: 400,
        },
        Point {
            khz: 700_000,
            mw: 200,
        },
        Point {
            khz: 400_000,
            mw: 90,
        },
    ];
    let mut votes = Controller::new(Table::new(&table).unwrap());
    sim.run(votes.apply(
        &mut async |r| core.throttle(&sim, &mut p.power, r).await,
        Vote::Budget(260),
    ))
    .unwrap();
    assert_eq!(core.cooling_limit(), Some(700_000));
    assert!(p.power.idle());
    let image = file.parse().unwrap();
    sim.run(core.start(&sim, &mut p.services(), &Boot::new(&image)))
        .unwrap();
    sim.run(core.suspend(&sim, &mut p.services())).unwrap();
    sim.run(votes.apply(
        &mut async |r| core.throttle(&sim, &mut p.power, r).await,
        Vote::User(2),
    ))
    .unwrap();
    assert_eq!(core.state(), State::Suspended);
    assert_eq!(history(&sim).len(), 3);
    sim.run(core.wake(&sim, &mut p.services())).unwrap();
    assert_eq!(core.cooling_limit(), Some(400_000));
    let mut notify = async |r| core.throttle(&sim, &mut p.power, r).await;
    sim.run(votes.apply(&mut notify, Vote::Pause(true)))
        .unwrap();
    sim.run(votes.apply(&mut notify, Vote::User(0))).unwrap();
    sim.run(votes.apply(&mut notify, Vote::Pause(false)))
        .unwrap();
    let expected: Vec<_> = [700_000, 400_000, 0, 700_000]
        .into_iter()
        .flat_map(|r| [(Gate, 1), (Limit, r), (Gate, 0)])
        .collect();
    assert_eq!(history(&sim), expected);
    stop(&sim, &mut core, &mut p);
}

fn reject(sim: &World, op: Opcode) {
    sim.with_device(|m, _| {
        m.control.inject(Faults {
            reject: Some((op, 17)),
            ..Faults::default()
        });
    });
}

#[test]
fn rejections_balance_only_temporary_blocks() {
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    for op in [Gate, Limit] {
        reject(&s, op);
        assert_eq!(
            s.run(c.throttle(&s, &mut p.power, 425_000)),
            Err(Error::Device(Fault::Status(17)))
        );
        assert_eq!(c.state(), State::Running);
        assert_eq!(c.cooling_limit(), None);
    }
    s.run(c.policy(&s, &mut p.power, Policy::BlockBus(true)))
        .unwrap();
    s.run(c.throttle(&s, &mut p.power, 500_000)).unwrap();
    assert_eq!(
        history(&s),
        [
            (Gate, 1),
            (Gate, 1),
            (Limit, 425_000),
            (Gate, 0),
            (Gate, 1),
            (Limit, 500_000)
        ]
    );
    stop(&s, &mut c, &mut p);
}

#[test]
fn refused_unblock_requires_recovery() {
    use core::{pin::pin, task::Poll};
    let s = world();
    let (mut c, mut p) = bring_up(&s);
    {
        let mut f = pin!(c.throttle(&s, &mut p.power, 625_000));
        for _ in 0..8 {
            assert_eq!(hw::exec::step(f.as_mut()), Poll::Pending);
            if history(&s).len() == 1 {
                break;
            }
            s.advance(us(5));
        }
        assert_eq!(history(&s), [(Opcode::BusControl, 1)]);
        reject(&s, Opcode::BusControl);
        assert_eq!(s.run(f.as_mut()), Err(Error::Device(Fault::Unblock(17))));
    }
    assert_eq!(c.state(), State::Failed);
    assert!(s.run(c.throttle(&s, &mut p.power, 400_000)).is_err());
    stop(&s, &mut c, &mut p);
}

#[test]
fn cancellation_while_firmware_has_a_temporary_block() {
    for us_cut in [5, 20, 35] {
        let s = world();
        let (mut c, mut p) = bring_up(&s);
        assert_eq!(
            s.run_within(us(us_cut), c.throttle(&s, &mut p.power, 600_000)),
            None
        );
        assert_eq!(c.state(), State::Updating);
        assert!(c.pending());
        assert_eq!(c.cooling_limit(), None);
        assert!(s.run(c.throttle(&s, &mut p.power, 300_000)).is_err());
        assert_eq!(history(&s).len(), (us_cut / 15) as usize);
        stop(&s, &mut c, &mut p);
    }
}
