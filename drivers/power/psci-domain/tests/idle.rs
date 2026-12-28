//! Clusters and the system against firmware that checks who is awake.
use hw::{Instant, Kind, NopHal};
use proptest::prelude::*;
use psci_domain::{
    Controller, Domain, Error, Fault, Idle, Invalid, Limits, Plan, State, Timing, Topology,
    Unsupported, Usage,
};
use psci_domain_model::Firmware;
use smccc::psci::{Entry, Format};

const ONLINE: u64 = 0xff;
const SYSTEM: u32 = 0x0200_c354;
const CLUSTER: u32 = 0x0100_0054;
const CORE: u32 = 0x4;

const fn us(n: u64) -> Instant {
    Instant::from_nanos(n * 1000)
}
const fn until(n: u64) -> Limits {
    Limits {
        wake: Some(us(n)),
        latency_us: u32::MAX,
    }
}
fn world(online: u64) -> (Firmware, psci::Controller, Controller<8>) {
    let mut fw = Firmware::new(Topology::CANOE, online);
    let mut service = psci::Controller::new(psci::Config::LINUX);
    let found = service.start(&NopHal, &mut fw).unwrap();
    assert!(found.os_initiated);
    service.set_mode(&mut fw, psci::Mode::Os).unwrap();
    let mut idle = Controller::new(Topology::CANOE, online).unwrap();
    idle.start(&NopHal, found.format, true).unwrap();
    (fw, service, idle)
}
fn sleep(fw: &mut Firmware, service: &psci::Controller, plan: Plan) -> Result<(), Error> {
    fw.cpu = plan.cpu();
    plan.run(service, fw, None, || ())
}
#[test]
fn last_cpu_takes_the_system_down() {
    let (mut fw, service, mut idle) = world(ONLINE);
    let mut plans = vec![];
    for cpu in 0..8 {
        let plan = idle.enter(cpu, us(0), Limits::ANY).unwrap();
        sleep(&mut fw, &service, plan).unwrap();
        plans.push(plan);
    }
    let params: Vec<u32> = fw.accepted.iter().map(|a| a.1).collect();
    assert_eq!(
        params,
        [CORE, CORE, CORE, CORE, CORE, CLUSTER, CORE, SYSTEM]
    );
    assert_eq!((plans[5].domains(), plans[7].domains()), (1, 6));
    assert_eq!((fw.dark(), idle.down()), (7, 7));
    // One CPU of the first cluster leaves the other one asleep.
    fw.wake(2);
    assert_eq!(idle.exit(plans[2], true), Ok(0b101));
    assert_eq!((fw.dark(), idle.down()), (2, 2));
    fw.wake(3);
    assert_eq!(idle.exit(plans[3], true), Ok(0));
    // Asleep twice.
    assert_eq!(
        idle.enter(4, us(0), Limits::ANY),
        Err(Invalid::Cpu(4).into())
    );
    assert_eq!(idle.exit(plans[3], true), Err(Invalid::Cpu(3).into()));
    let last = idle.exit(plans[7], true).unwrap();
    assert_eq!(last, 2);
    let one = Usage {
        entered: 1,
        rejected: 0,
    };
    assert_eq!(idle.usage(1), Some(one));
    assert_eq!(idle.usage(2), Some(one));
    assert_eq!(idle.usage(8), None);
}
#[test]
fn the_nearest_wake_and_latency_decide() {
    let run = |other: Limits, last: Limits| {
        let (mut fw, service, mut idle) = world(0b11);
        let plan = idle.enter(0, us(0), other).unwrap();
        sleep(&mut fw, &service, plan).unwrap();
        let plan = idle.enter(1, us(0), last).unwrap();
        plan.state().map(|s| s.id)
    };
    let any = Limits::ANY;
    let latency = |latency_us| Limits {
        wake: None,
        latency_us,
    };
    assert_eq!(run(any, any), Some(SYSTEM));
    // Shortest useful time and entry time: 10150 + 2800 us.
    assert_eq!(run(until(12_950), any), Some(SYSTEM));
    assert_eq!(run(until(12_949), any), Some(CLUSTER));
    assert_eq!(run(any, until(11_294)), Some(CLUSTER));
    assert_eq!(run(any, until(11_293)), Some(CORE));
    assert_eq!(run(any, until(560)), Some(CORE));
    assert_eq!(run(any, until(559)), None);
    assert_eq!(run(latency(4399), any), Some(CLUSTER));
    assert_eq!(run(any, latency(1982)), Some(CORE));
    assert_eq!(run(any, latency(128)), None);
    // A CPU in the plain wait keeps the cluster up.
    assert_eq!(run(latency(128), any), Some(CORE));
}
#[test]
fn a_cpu_that_wakes_in_between() {
    let (mut fw, service, mut idle) = world(0b11);
    let first = idle.enter(0, us(0), Limits::ANY).unwrap();
    sleep(&mut fw, &service, first).unwrap();
    let last = idle.enter(1, us(0), Limits::ANY).unwrap();
    fw.wake(0);
    assert_eq!(idle.exit(first, true), Ok(0b101));
    let refused = sleep(&mut fw, &service, last);
    assert_eq!(refused, Err(Fault::Refused(Kind::Device).into()));
    assert_eq!(idle.exit(last, false), Ok(0));
    assert_eq!(
        idle.usage(2),
        Some(Usage {
            entered: 0,
            rejected: 1
        })
    );
    assert_eq!(idle.down(), 0);
}
#[test]
fn offline_cpus_do_not_count() {
    let (mut fw, service, mut idle) = world(0b1100_0001);
    let plan = idle.enter(0, us(0), Limits::ANY).unwrap();
    assert_eq!(plan.domains(), 1);
    sleep(&mut fw, &service, plan).unwrap();
    assert_eq!(idle.set_online(0, false), Err(Invalid::Cpu(0).into()));
    idle.exit(plan, true).unwrap();
    fw.awake = 0b1100_0000;
    idle.set_online(0, false).unwrap();
    // The first cluster has no running CPU at all.
    let six = idle.enter(6, us(0), Limits::ANY).unwrap();
    sleep(&mut fw, &service, six).unwrap();
    let seven = idle.enter(7, us(0), Limits::ANY).unwrap();
    assert_eq!(seven.domains(), 0b110);
    sleep(&mut fw, &service, seven).unwrap();
    assert_eq!(
        idle.enter(0, us(0), Limits::ANY),
        Err(Invalid::Cpu(0).into())
    );
    idle.set_online(0, true).unwrap();
    for cpu in [8, 64] {
        assert_eq!(idle.set_online(cpu, true), Err(Invalid::Cpu(cpu).into()));
        assert_eq!(
            idle.enter(cpu, us(0), Limits::ANY),
            Err(Invalid::Cpu(cpu).into())
        );
    }
}
#[test]
fn platform_mode_has_only_cpu_states() {
    let mut fw = Firmware::new(Topology::CANOE, 1);
    fw.modes = false;
    let mut service = psci::Controller::new(psci::Config::LINUX);
    let found = service.start(&NopHal, &mut fw).unwrap();
    assert!(!found.os_initiated);
    let mut idle = Controller::<8>::new(Topology::CANOE, 1).unwrap();
    idle.start(&NopHal, found.format, found.os_initiated)
        .unwrap();
    let plan = idle.enter(0, us(0), Limits::ANY).unwrap();
    assert_eq!((plan.domains(), plan.state().unwrap().id), (0, CORE));
    sleep(&mut fw, &service, plan).unwrap();
}
#[test]
fn lifecycle() {
    let mut idle = Controller::<8>::new(Topology::CANOE, ONLINE).unwrap();
    let state = Err(Invalid::State.into());
    assert_eq!(
        idle.enter(0, us(0), Limits::ANY),
        Err(Invalid::State.into())
    );
    assert_eq!(idle.stop(&NopHal), state);
    idle.start(&NopHal, Format::Extended, true).unwrap();
    assert_eq!(idle.start(&NopHal, Format::Extended, true), state);
    let plan = idle.enter(0, us(0), Limits::ANY).unwrap();
    assert_eq!(idle.stop(&NopHal), state);
    idle.exit(plan, true).unwrap();
    idle.stop(&NopHal).unwrap();
    assert_eq!(idle.state(), State::Stopped);
}
const TIMING: Timing = Timing {
    entry_us: 1,
    exit_us: 1,
    minimum_us: 1,
};
#[test]
fn a_state_that_loses_the_context_needs_an_entry() {
    const OFF: &[Idle] = &[Idle {
        param: 0x4000_0003,
        timing: TIMING,
    }];
    const ONE: Topology = Topology {
        cpus: &[OFF],
        domains: &[],
    };
    let mut fw = Firmware::new(ONE, 1);
    let mut service = psci::Controller::new(psci::Config::LINUX);
    service.start(&NopHal, &mut fw).unwrap();
    let mut idle = Controller::<1>::new(ONE, 1).unwrap();
    // The old format has no bit 30.
    let r = idle.start(&NopHal, Format::Original, true);
    assert_eq!(r, Err(Unsupported::Parameter(0x4000_0003).into()));
    idle.start(&NopHal, Format::Extended, true).unwrap();
    let plan = idle.enter(0, us(0), Limits::ANY).unwrap();
    let r = plan.run(&service, &mut fw, None, || ());
    assert_eq!(r, Err(Invalid::Entry.into()));
    let entry = Entry::new(0x8000_0000, 7);
    plan.run(&service, &mut fw, entry, || ()).unwrap();
    idle.exit(plan, true).unwrap();
    let plan = idle.enter(0, us(0), until(1)).unwrap();
    let mut waits = 0;
    plan.run(&service, &mut fw, None, || waits += 1).unwrap();
    assert_eq!(waits, 1);
}
#[test]
fn broken_topologies() {
    const NONE: &[Idle] = &[];
    const CPUS: &[&[Idle]] = &[NONE, NONE];
    const fn domain(cpus: u64, parent: Option<u8>) -> Domain {
        Domain {
            cpus,
            parent,
            states: NONE,
        }
    }
    const BAD: [&[Domain]; 7] = [
        &[domain(0, None)],
        &[domain(4, None)],
        &[domain(1, Some(0))],
        &[domain(1, Some(1))],
        &[domain(3, Some(1)), domain(1, None)],
        &[domain(1, None), domain(3, None)],
        &[domain(1, None); 9],
    ];
    for domains in BAD {
        let t = Topology {
            cpus: CPUS,
            domains,
        };
        assert!(!t.valid(2), "{domains:?}");
        assert_eq!(
            Controller::<2>::new(t, 0).err(),
            Some(Invalid::Topology.into())
        );
    }
    assert!(!Topology::CANOE.valid(7));
    assert!(Controller::<8>::new(Topology::CANOE, 0x100).is_err());
}
/// Take the firmware away at each call.
#[test]
fn removal() {
    let run = |left: Option<usize>| -> (usize, Result<(), Error>) {
        let mut fw = Firmware::new(Topology::CANOE, 0b11);
        fw.calls_left = left;
        let r = (|| {
            let mut service = psci::Controller::new(psci::Config::LINUX);
            let gone = |_| Error::Gone;
            let found = service.start(&NopHal, &mut fw).map_err(gone)?;
            service.set_mode(&mut fw, psci::Mode::Os).map_err(gone)?;
            let mut idle = Controller::<8>::new(Topology::CANOE, 0b11)?;
            idle.start(&NopHal, found.format, true)?;
            for round in 0..2 {
                let first = idle.enter(0, us(round), Limits::ANY)?;
                let slept = sleep(&mut fw, &service, first);
                let last = idle.enter(1, us(round), Limits::ANY)?;
                let also = sleep(&mut fw, &service, last);
                fw.awake = 0b11;
                idle.exit(first, slept.is_ok())?;
                idle.exit(last, also.is_ok())?;
                assert_eq!(idle.down(), 0);
                slept.and(also)?;
            }
            idle.stop(&NopHal)
        })();
        (fw.calls, r)
    };
    let (calls, r) = run(None);
    r.unwrap();
    println!("{calls} calls");
    for k in 0..calls {
        assert_eq!(run(Some(k)).1, Err(Error::Gone), "k={k}");
    }
}
#[test]
fn send() {
    hw::testing::assert_send(&Controller::<8>::new(Topology::CANOE, 0).unwrap());
}
proptest! {
    // Any order of sleep and wake: the firmware never refuses while the lock
    // covers the call too, and both agree on which domains sleep.
    #[test]
    fn firmware_agrees(steps in prop::collection::vec((0usize..8, 0u64..30_000), 0..80)) {
        let (mut fw, service, mut idle) = world(ONLINE);
        let mut plans = [None; 8];
        for (cpu, wait) in steps {
            if let Some(plan) = plans[cpu].take() {
                fw.wake(cpu);
                idle.exit(plan, true).unwrap();
            } else {
                let plan = idle.enter(cpu, us(0), until(wait)).unwrap();
                sleep(&mut fw, &service, plan).unwrap();
                plans[cpu] = Some(plan);
            }
            prop_assert_eq!(idle.down() & !fw.dark(), 0);
        }
        prop_assert_eq!(fw.refused.len(), 0);
    }
}
