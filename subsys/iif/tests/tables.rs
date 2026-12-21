//! Independent firmware reads and writes on simulated DMA tables.
use hw::{Bound, BusAddr, DmaBuffer, NopHal, dma::HostDma, testing::assert_send, time::us};
use iif::{
    Completion, Definition, Error, Failure, Fault, Fence, Grants, Invalid, Ip, Manager, Mask,
    Point, Progress, Sample, TABLE_BYTES, Tables, Wait,
};
use probe::audit;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim, SimDma};
type World = Sim<FlatRegs>;
type Service = Manager<SimDma<FlatRegs>, SimDma<FlatRegs>, 8>;
fn world() -> World {
    Sim::new(FlatRegs::new(16), DMA_BASE)
}
fn manager(simulator: &World, grants: Grants) -> Service {
    let t = Tables::new(
        simulator.alloc(TABLE_BYTES, 64),
        simulator.alloc(TABLE_BYTES, 64),
    )
    .unwrap();
    Manager::new(t, grants).unwrap()
}
fn tables(simulator: &World) -> Service {
    manager(simulator, Grants::EXCLUSIVE)
}
fn addr(owner: &Service, f: Fence, signal: bool) -> BusAddr {
    owner.tables().mappings()[usize::from(signal)]
        .addr
        .offset(8 * u64::from(f.id()))
}
fn raw(simulator: &World, owner: &Service, f: Fence, signal: bool) -> [u8; 8] {
    let mut bytes = [0; 8];
    simulator.with_bus(|b| b.read(addr(owner, f, signal), &mut bytes));
    bytes
}
fn publish(simulator: &World, owner: &Service, f: Fence, value: [u8; 8]) {
    simulator.with_bus(|b| b.write(addr(owner, f, true), &value));
}

#[test]
fn grants_only_touch_the_selected_partition() {
    let simulator = world();
    let grants = Grants::NONE.with(Ip::Tpu, 1022, 2).unwrap();
    let mut owner = manager(&simulator, grants);
    let first = Definition {
        waiters: Mask::DSP,
        ..Definition::single(Ip::Tpu, 0x123)
    };
    let a = owner.create(&simulator, first).unwrap();
    let b = owner
        .create(&simulator, Definition::reusable(Ip::Tpu, 1, 12))
        .unwrap();
    assert_eq!(a.id(), 2046);
    assert_eq!(b.id(), 2047);
    assert_eq!(raw(&simulator, &owner, a, false), [1, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(
        raw(&simulator, &owner, a, true),
        [0x23, 1, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(raw(&simulator, &owner, b, false), [0, 1, 0, 0, 0, 0, 0, 0]);
    assert_eq!(raw(&simulator, &owner, b, true), [0, 0, 0, 12, 0, 0, 0, 0]);
    assert_eq!(
        owner.create(&simulator, first),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(
        owner.create(&simulator, Definition::single(Ip::Dsp, 1)),
        Err(Invalid::Capacity.into())
    );
    assert!(grants.with(Ip::Tpu, 1023, 2).is_err());
    owner.retire(a).unwrap();
    let c = owner.create(&simulator, first).unwrap();
    assert_eq!(c.id(), a.id());
    assert_ne!(c, a);
    assert_eq!(owner.state(a), Err(Invalid::Fence.into()));
    assert_eq!(owner.allocated(), 2);
}
#[test]
fn invalid_grants_and_definitions_leave_storage_unmodified() {
    let simulator = world();
    let mut owner = tables(&simulator);
    assert_eq!(
        owner.create(&simulator, Definition::single(Ip::Host, 0)),
        Err(Invalid::Config.into())
    );
    assert_eq!(
        owner.create(&simulator, Definition::reusable(Ip::Host, 1, 0)),
        Err(Invalid::Timeline.into())
    );
    let invalid = Definition {
        waiters: Mask(4),
        ..Definition::single(Ip::Host, 1)
    };
    assert_eq!(
        owner.create(&simulator, invalid),
        Err(Invalid::Config.into())
    );
    assert_eq!(owner.allocated(), 0);
    let make = |base| HostDma::new(vec![0; TABLE_BYTES], BusAddr(base));
    assert!(Tables::new(make(4096), make(4096)).is_err());
    assert!(Tables::new(make(1), make(0x10_0000)).is_err());
    assert!(Tables::new(make(8), make(u64::MAX - 7)).is_err());
    assert!(
        Tables::new(
            simulator.alloc(TABLE_BYTES - 1, 64),
            simulator.alloc(TABLE_BYTES, 64)
        )
        .is_err()
    );
}

#[test]
fn two_host_producers_and_two_waiters_have_independent_lifetimes() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let fence = owner
        .create(&simulator, Definition::single(Ip::Host, 2))
        .unwrap();
    assert_eq!(fence.id(), 3072);
    let mut consumer = owner
        .submit::<1>(&simulator, Ip::Dsp, &[fence], &[])
        .unwrap();
    let mut consumer2 = owner
        .submit::<1>(&simulator, Ip::Dsp, &[fence], &[])
        .unwrap();
    let mut a = owner
        .submit::<1>(&simulator, Ip::Host, &[], &[fence])
        .unwrap();
    assert_eq!(owner.producers_submitted(&[fence]), Ok(false));
    let mut b = owner
        .submit::<1>(&simulator, Ip::Host, &[], &[fence])
        .unwrap();
    assert_eq!(owner.producers_submitted(&[fence]), Ok(true));
    assert_eq!(owner.required(), Mask::DSP);
    assert_eq!(raw(&simulator, &owner, fence, false)[0], 1);
    owner
        .finish(
            &simulator,
            &mut b,
            Completion::Host(Some(Failure::Cancelled)),
        )
        .unwrap();
    assert_eq!(
        raw(&simulator, &owner, fence, true),
        [1, 0, 1, 0, 1, 0, 0, 0]
    );
    assert_eq!(owner.delivery(Ip::Dsp), None);
    assert_eq!(owner.take_update(fence), Ok(None));
    owner
        .finish(&simulator, &mut a, Completion::Host(None))
        .unwrap();
    assert_eq!(
        owner.take_update(fence),
        Ok(Some(Sample {
            progress: Progress::Remaining(0),
            error: Some(Failure::Cancelled)
        }))
    );
    assert_eq!(owner.take_update(fence), Ok(None));
    let pending = owner.delivery(Ip::Dsp).unwrap();
    assert_eq!(pending.fence(), fence);
    assert_eq!(owner.delivery(Ip::Dsp), Some(pending));
    owner
        .finish(&simulator, &mut consumer, Completion::Device)
        .unwrap();
    assert_eq!(owner.state(fence).unwrap().active, Mask::DSP);
    owner
        .finish(&simulator, &mut consumer2, Completion::Device)
        .unwrap();
    assert_eq!(owner.retire(fence), Err(Invalid::Busy.into()));
    owner.delivered(pending).unwrap();
    assert_eq!(owner.delivered(pending), Err(Invalid::Token.into()));
    owner.retire(fence).unwrap();
    assert_eq!(owner.required(), Mask::NONE);
    let trace = simulator.records();
    assert_eq!(audit::sync(&trace, &[]).collect::<Vec<_>>(), []);
}

#[test]
fn batches_validate_before_mutating_and_rollback_before_publication() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let a = owner
        .create(&simulator, Definition::single(Ip::Tpu, 1))
        .unwrap();
    let b = owner
        .create(&simulator, Definition::single(Ip::Dsp, 1))
        .unwrap();
    assert_eq!(
        owner
            .submit::<1>(&simulator, Ip::Dsp, &[a], &[b])
            .unwrap_err(),
        Invalid::Capacity.into()
    );
    assert_eq!(
        owner
            .submit::<2>(&simulator, Ip::Dsp, &[a, a], &[])
            .unwrap_err(),
        Invalid::Duplicate.into()
    );
    assert_eq!(
        owner
            .submit::<2>(&simulator, Ip::Dsp, &[b], &[b])
            .unwrap_err(),
        Invalid::Duplicate.into()
    );
    assert_eq!(
        owner
            .submit::<2>(&simulator, Ip::Dsp, &[], &[b, b])
            .unwrap_err(),
        Invalid::Duplicate.into()
    );
    assert_eq!(
        owner
            .submit::<2>(&simulator, Ip::Tpu, &[a], &[b])
            .unwrap_err(),
        Invalid::Producer.into()
    );
    assert_eq!(raw(&simulator, &owner, a, false)[0], 0);
    let mut request = owner.submit::<2>(&simulator, Ip::Dsp, &[a], &[b]).unwrap();
    assert_eq!(request.inputs(), [a]);
    assert_eq!(request.outputs(), [b]);
    assert_eq!(request.ip(), Ip::Dsp);
    assert_eq!(
        owner
            .submit::<1>(&simulator, Ip::Dsp, &[], &[b])
            .unwrap_err(),
        Invalid::Producer.into()
    );
    assert_eq!(owner.retire(a), Err(Invalid::Busy.into()));
    assert_eq!(owner.retire(b), Err(Invalid::Busy.into()));
    owner.withdraw(&mut request).unwrap();
    assert!(!request.active());
    assert_eq!(owner.state(b).unwrap().unsubmitted(), 1);
    assert_eq!(owner.withdraw(&mut request), Err(Invalid::Token.into()));
    owner.retire(a).unwrap();
    owner.retire(b).unwrap();
}

#[test]
fn device_owned_completion_never_rewrites_the_producer_table() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let f = owner
        .create(&simulator, Definition::single(Ip::Dsp, 1))
        .unwrap();
    let mut p = owner.submit::<1>(&simulator, Ip::Dsp, &[], &[f]).unwrap();
    let mut q = owner.submit::<1>(&simulator, Ip::Tpu, &[f], &[]).unwrap();
    assert_eq!(
        owner.finish(&simulator, &mut p, Completion::Host(None)),
        Err(Invalid::Producer.into())
    );
    assert_eq!(
        owner.finish(&simulator, &mut p, Completion::Device),
        Err(Invalid::Pending.into())
    );
    assert_eq!(owner.state(f).unwrap().outstanding(), 1);
    let firmware = [0, 0, 1, 0, 14, 11, 12, 13];
    publish(&simulator, &owner, f, firmware);
    owner
        .finish(&simulator, &mut p, Completion::Device)
        .unwrap();
    assert_eq!(raw(&simulator, &owner, f, true), firmware);
    assert_eq!(
        owner.refresh(&simulator, f).unwrap().error,
        Some(Failure::Unavailable)
    );
    assert!(owner.take_update(f).unwrap().is_some());
    assert_eq!(owner.delivery(Ip::Tpu), None);
    owner
        .finish(&simulator, &mut q, Completion::Device)
        .unwrap();
    owner.retire(f).unwrap();
}

#[test]
fn all_output_signals_must_arrive_before_software_completion() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let f = owner
        .create(&simulator, Definition::single(Ip::Dsp, 1))
        .unwrap();
    let g = owner
        .create(&simulator, Definition::single(Ip::Dsp, 1))
        .unwrap();
    let mut p = owner
        .submit::<2>(&simulator, Ip::Dsp, &[], &[f, g])
        .unwrap();
    publish(&simulator, &owner, f, [0; 8]);
    assert_eq!(
        owner.finish(&simulator, &mut p, Completion::Device),
        Err(Invalid::Pending.into())
    );
    assert!(p.active());
    assert_eq!(owner.state(f).unwrap().outstanding(), 1);
    publish(&simulator, &owner, g, [0; 8]);
    owner
        .finish(&simulator, &mut p, Completion::Device)
        .unwrap();
    assert_eq!(
        owner.finish(&simulator, &mut p, Completion::Device),
        Err(Invalid::Token.into())
    );
    assert_eq!(owner.state(g).unwrap().completed, 1);
}

#[test]
fn quiesced_recovery_preserves_prior_status_and_publishes_missing_failures() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let def = Definition {
        waiters: Mask::DSP | Mask::HOST,
        ..Definition::single(Ip::Tpu, 1)
    };
    let ready = owner.create(&simulator, def).unwrap();
    let missing = owner.create(&simulator, def).unwrap();
    let mut work = owner
        .submit::<2>(&simulator, Ip::Tpu, &[], &[ready, missing])
        .unwrap();
    publish(&simulator, &owner, ready, [0; 8]);
    owner
        .finish(
            &simulator,
            &mut work,
            Completion::Quiesced(Failure::Aborted),
        )
        .unwrap();
    assert_eq!(raw(&simulator, &owner, ready, true), [0; 8]);
    assert_eq!(
        raw(&simulator, &owner, missing, true),
        [0, 0, 1, 0, 10, 0, 0, 0]
    );
    let d = owner.delivery(Ip::Dsp).unwrap();
    assert_eq!(d.fence(), missing);
    assert_eq!(owner.delivery(Ip::Host), None);
    owner.delivered(d).unwrap();
    owner.retire(ready).unwrap();
    owner.retire(missing).unwrap();
}

#[test]
fn reusable_intervals_coalesce_and_preserve_later_wakes() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let f = owner
        .create(
            &simulator,
            Definition {
                waiters: Mask::DSP,
                ..Definition::reusable(Ip::Host, 1, 6)
            },
        )
        .unwrap();
    owner
        .subscribe(&simulator, f, Point { start: 2, count: 2 })
        .unwrap();
    owner.subscribe(&simulator, f, Point::onward(5)).unwrap();
    owner.subscribe(&simulator, f, Point::onward(20)).unwrap();
    assert_eq!(
        owner.subscribe(&simulator, f, Point::onward(22)),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(
        raw(&simulator, &owner, f, false),
        [1, 1, 2, 2, 5, 255, 20, 255]
    );
    assert_eq!(
        owner.advance(&simulator, f, None),
        Err(Invalid::Producer.into())
    );
    let mut p = owner.submit::<1>(&simulator, Ip::Host, &[], &[f]).unwrap();
    owner.advance(&simulator, f, None).unwrap();
    assert_eq!(owner.take_update(f), Ok(None));
    owner.advance(&simulator, f, None).unwrap();
    let old = owner.delivery(Ip::Dsp).unwrap();
    owner.advance(&simulator, f, None).unwrap();
    assert_eq!(owner.delivered(old), Err(Invalid::Token.into()));
    owner.delivered(owner.delivery(Ip::Dsp).unwrap()).unwrap();
    assert_eq!(
        owner.take_update(f).unwrap().unwrap().progress,
        Progress::Timeline(3)
    );
    owner.advance(&simulator, f, None).unwrap();
    assert_eq!(owner.delivery(Ip::Dsp), None);
    owner.advance(&simulator, f, None).unwrap();
    assert!(owner.delivery(Ip::Dsp).is_some());
    let expired = owner.advance(&simulator, f, None).unwrap();
    assert_eq!(expired.error, Some(Failure::Deadline));
    assert_eq!(raw(&simulator, &owner, f, true), [6, 0, 1, 6, 4, 0, 0, 0]);
    assert_eq!(
        owner.advance(&simulator, f, None),
        Err(Invalid::Timeline.into())
    );
    owner
        .finish(&simulator, &mut p, Completion::Host(None))
        .unwrap();
    owner.delivered(owner.delivery(Ip::Dsp).unwrap()).unwrap();
    owner.retire(f).unwrap();
}

#[test]
fn firmware_timeline_is_monotonic_and_wait_is_bounded() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let f = owner
        .create(&simulator, Definition::reusable(Ip::Tpu, 1, 9))
        .unwrap();
    owner.subscribe(&simulator, f, Point::onward(3)).unwrap();
    let b = Bound::new(us(25), us(5));
    assert!(matches!(
        simulator.run(owner.wait(&simulator, f, 1, b)),
        Err(Error::Timeout {
            waiting_for: Wait::Signal,
            ..
        })
    ));
    publish(&simulator, &owner, f, [4, 0, 0, 9, 0, 0, 0, 0]);
    assert_eq!(
        simulator
            .run(owner.wait(&simulator, f, 2, b))
            .unwrap()
            .progress,
        Progress::Timeline(4)
    );
    assert!(owner.take_update(f).unwrap().is_some());
    publish(&simulator, &owner, f, [1, 0, 0, 9, 0, 0, 0, 0]);
    assert_eq!(owner.refresh(&simulator, f), Err(Fault::Regression.into()));
    publish(&simulator, &owner, f, [4, 0, 1, 8, 0, 0, 0, 0]);
    assert_eq!(owner.refresh(&simulator, f), Err(Fault::Data.into()));
    publish(&simulator, &owner, f, [4, 0, 1, 9, 0, 0, 0, 0]);
    assert_eq!(
        simulator
            .run(owner.wait(&simulator, f, 255, b))
            .unwrap()
            .error,
        Some(Failure::Cancelled)
    );
}
#[test]
fn owner_identity_and_active_references_prevent_early_recycling() {
    let simulator = world();
    let mut owner = tables(&simulator);
    let mut other = tables(&simulator);
    let f = owner
        .create(&simulator, Definition::single(Ip::Aoc, 1))
        .unwrap();
    let mut t = owner.submit::<1>(&simulator, Ip::Aoc, &[], &[f]).unwrap();
    assert_eq!(other.withdraw(&mut t), Err(Invalid::Token.into()));
    owner.withdraw(&mut t).unwrap();
    owner.retire(f).unwrap();
    let (w, r) = owner.into_tables().into_buffers();
    assert_eq!((w.len(), r.len()), (TABLE_BYTES, TABLE_BYTES));
}

#[test]
fn wait_future_is_send_and_bounded() {
    let h = NopHal::new();
    let tables = Tables::new(
        HostDma::new(vec![0; TABLE_BYTES], BusAddr(0x1000)),
        HostDma::new(vec![0; TABLE_BYTES], BusAddr(0x3_0000)),
    )
    .unwrap();
    let mut owner = Manager::<_, _, 2>::new(tables, Grants::EXCLUSIVE).unwrap();
    let f = owner.create(&h, Definition::single(Ip::Dsp, 1)).unwrap();
    let wait = owner.wait(&h, f, 0, Bound::new(us(10), us(1)));
    assert_send(&wait);
    let bytes = core::mem::size_of_val(&wait);
    eprintln!("IIF wait future {bytes} bytes");
    assert!(bytes < 1024);
}

proptest! {
    #[test]
    fn generated_host_signals_do_not_wrap(n in 1u16..=16,early in any::<u8>()){
        let simulator=world();let mut owner=tables(&simulator);
        let f=owner.create(&simulator,Definition::single(Ip::Host,n)).unwrap();
        for i in 0..n{
            let mut t=owner.submit::<1>(&simulator,Ip::Host,&[],&[f]).unwrap();
            let error=(i==u16::from(early)%n).then_some(Failure::Internal);
            owner.finish(&simulator,&mut t,Completion::Host(error)).unwrap();
            let v=owner.refresh(&simulator,f).unwrap();
            prop_assert_eq!(v.progress,Progress::Remaining(n-i-1));
            prop_assert_eq!(v.ready(0),i+1==n);
        }
        prop_assert_eq!(owner.state(f).unwrap().sample.error,Some(Failure::Internal));
    }
    #[test]
    fn generated_processor_banks_are_distinct(first in 0u16..1024){
        let simulator=world();
        let mut grants=Grants::NONE;
        let ips=[Ip::Dsp,Ip::Tpu,Ip::Host,Ip::Iris0,Ip::Aoc,Ip::Iris1];
        for ip in ips{grants=grants.with(ip,first,1).unwrap();}
        let mut owner=manager(&simulator,grants);
        for ip in ips{
            let f=owner.create(&simulator,Definition::single(ip,1)).unwrap();
            prop_assert_eq!(f.id(),1024*ip as u16+first);
            prop_assert_eq!(Ip::from_raw((f.id()/1024) as u8),Some(ip));
        }
    }
}
