//! Multiple partition identities and atomic publication of measurements.
use hw::{
    Bound, BusAddr, DmaBuffer, Kind, NopHal,
    dma::HostDma,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_sleep_stats::{
    Binding, Change, Config, Controller, Error, Fault, Invalid, Record, Slot, Source, State, Wait,
    stable,
};
use qcom_sleep_stats_model::{Action, Model};
use rpmh_stats::item;
use sim::{DMA_BASE, FlatRegs, Sim};
const BASE: Source = Source {
    partition: Some(2),
    item: item::ISLAND,
};
const OTHER: Source = Source {
    partition: Some(3),
    item: item::ISLAND,
};
const A: Binding = Binding {
    source: BASE,
    offset: 3,
    len: 32,
};
const B: Binding = Binding {
    source: OTHER,
    offset: 64,
    len: 35,
};
const FIRST: Record = Record {
    version: 1,
    count: 2,
    last_entered: 12,
    last_exited: 60,
    accumulated: 50,
};
const OPEN: Record = Record {
    count: 3,
    last_entered: 75,
    ..FIRST
};
const CFG: Config = Config {
    frequency: 1000,
    stable: Bound::new(us(120), us(20)),
};
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
#[test]
fn common_time_and_open_intervals() {
    let s = world();
    let mem = s.alloc(100, 64);
    let mut m = Model::new(mem.bus_addr(), 100);
    m.write(&s, A.offset, FIRST);
    m.write(&s, B.offset, OPEN);
    let mut slots = [Slot::new(A), Slot::new(B)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    c.start(&s, &mem).unwrap();
    assert_eq!(s.run(c.collect(&s, &mem, || m.read(&s))), Ok(100));
    assert_eq!(m.reads, 1);
    let first = c.sample(BASE).unwrap();
    let second = c.sample(OTHER).unwrap();
    assert_eq!(first.change, Change::Baseline);
    assert_eq!(first.observation.now, second.observation.now);
    assert_eq!(first.total, ms(50));
    assert_eq!(second.total, ms(75));
    m.tick += 50;
    s.run(c.collect(&s, &mem, || m.read(&s))).unwrap();
    for (source, pct) in [(BASE, 0), (OTHER, 100)] {
        let Change::Period(period) = c.sample(source).unwrap().change else {
            unreachable!()
        };
        assert_eq!(period.percent(), pct);
        assert_eq!(period.elapsed(), 50);
    }
    c.stop(&s);
    assert!(c.sample(BASE).is_none());
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn complete_rescan_on_concurrent_update() {
    let s = world();
    let mem = s.alloc(100, 64);
    let mut m = Model::new(mem.bus_addr(), 100);
    m.write(&s, A.offset, FIRST);
    m.write(&s, B.offset, FIRST);
    m.actions.extend([
        Action::Write(A.offset, OPEN),
        Action::Write(B.offset, OPEN),
        Action::Set(104),
    ]);
    let mut slots = [Slot::new(A), Slot::new(B)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    c.start(&s, &mem).unwrap();
    assert_eq!(s.run(c.collect(&s, &mem, || m.read(&s))), Ok(104));
    assert_eq!(m.reads, 3);
    for value in c.slots() {
        let sample = value.sample().unwrap();
        assert_eq!(sample.record, OPEN);
        assert_eq!(sample.observation.now, 104);
    }
}
#[test]
fn timer_reversal_and_restart() {
    let s = world();
    let mem = s.alloc(100, 64);
    let m = Model::new(mem.bus_addr(), 100);
    m.write(&s, A.offset, FIRST);
    m.write(&s, B.offset, OPEN);
    let mut slots = [Slot::new(A), Slot::new(B)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    c.start(&s, &mem).unwrap();
    for (time, state) in [
        (100, Change::Baseline),
        (100, Change::Repeated),
        (92, Change::Discontinuity),
    ] {
        s.run(c.collect(&s, &mem, || Ok(time))).unwrap();
        assert_eq!(c.sample(BASE).unwrap().change, state);
    }
    c.invalidate(OTHER).unwrap();
    assert!(c.sample(OTHER).is_none());
    m.write(
        &s,
        A.offset,
        Record {
            version: 3,
            ..FIRST
        },
    );
    s.run(c.collect(&s, &mem, || Ok(200))).unwrap();
    assert_eq!(c.sample(BASE).unwrap().change, Change::Discontinuity);
    assert_eq!(c.sample(OTHER).unwrap().change, Change::Baseline);
}
#[test]
fn malformed_timeline_never_publishes_partial_data() {
    let s = world();
    let mem = s.alloc(100, 64);
    let mut m = Model::new(mem.bus_addr(), 100);
    m.write(&s, A.offset, FIRST);
    m.write(&s, B.offset, FIRST);
    let mut slots = [Slot::new(A), Slot::new(B)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    c.start(&s, &mem).unwrap();
    s.run(c.collect(&s, &mem, || m.read(&s))).unwrap();
    m.tick = 125;
    m.write(&s, A.offset, OPEN);
    for invalid in [
        Record {
            last_entered: 126,
            ..FIRST
        },
        Record {
            accumulated: u64::MAX,
            ..OPEN
        },
    ] {
        m.write(&s, B.offset, invalid);
        assert_eq!(
            s.run(c.collect(&s, &mem, || m.read(&s))),
            Err(Error::Device(Fault::Timeline))
        );
        assert_eq!(c.sample(BASE).unwrap().record, FIRST);
        assert_eq!(c.sample(OTHER).unwrap().record, FIRST);
    }
}
#[test]
fn timeouts_and_cancellation() {
    let s = world();
    let mem = s.alloc(100, 64);
    let mut m = Model::new(mem.bus_addr(), 100);
    let mut slots = [Slot::new(A)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    c.start(&s, &mem).unwrap();
    s.run(c.collect(&s, &mem, || m.read(&s))).unwrap();
    let old = c.sample(BASE);
    m.actions
        .extend((0..24).map(|i| Action::Write(A.offset, Record { count: i, ..FIRST })));
    assert!(
        s.run_within(us(5), c.collect(&s, &mem, || m.read(&s)))
            .is_none()
    );
    assert_eq!(c.sample(BASE), old);
    assert!(matches!(
        s.run(c.collect(&s, &mem, || m.read(&s))),
        Err(Error::Timeout {
            waiting_for: Wait::Stable,
            ..
        })
    ));
    assert_eq!(c.sample(BASE), old);
    m.actions.clear();
    m.actions.push_back(Action::Fail(Kind::Timeout));
    assert_eq!(
        s.run(c.collect(&s, &mem, || m.read(&s))),
        Err(Error::Device(Fault::Counter(Kind::Timeout)))
    );
    s.run(c.collect(&s, &mem, || m.read(&s))).unwrap();
    assert_ne!(c.sample(BASE), old);
}
#[test]
fn identity_and_mapping_checks() {
    let s = world();
    let mem = s.alloc(100, 64);
    for invalid in [Binding { source: BASE, ..B }, Binding { offset: 34, ..B }] {
        assert!(matches!(
            Controller::new(&mut [Slot::new(A), Slot::new(invalid)], CFG),
            Err(Error::Invalid(Invalid::Duplicate))
        ));
    }
    assert!(matches!(
        Controller::new(&mut [], CFG),
        Err(Error::Invalid(Invalid::Empty))
    ));
    assert!(matches!(
        Controller::new(&mut [Slot::new(A)], Config::new(0)),
        Err(Error::Invalid(Invalid::Frequency))
    ));
    let mut slots = [Slot::new(A), Slot::new(B)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    let short = s.alloc(98, 64);
    assert_eq!(c.start(&s, &short), Err(Error::Invalid(Invalid::Mapping)));
    c.start(&s, &mem).unwrap();
    assert_eq!(
        s.run(c.collect(&s, &s.alloc(100, 64), || Ok(200))),
        Err(Error::Invalid(Invalid::Mapping))
    );
}
#[test]
fn single_record_bounds() {
    let s = world();
    let mem = s.alloc(35, 64);
    let m = Model::new(mem.bus_addr(), 100);
    m.write(&s, A.offset, OPEN);
    assert_eq!(
        s.run(stable(&s, &mem, 3, Wait::Stable, CFG.stable)),
        Ok(Some(OPEN))
    );
    assert_eq!(
        s.run(stable(&s, &mem, 4, Wait::Stable, CFG.stable)),
        Ok(None)
    );
    assert_eq!(
        s.run(stable(&s, &mem, usize::MAX, Wait::Stable, CFG.stable)),
        Ok(None)
    );
}
#[test]
fn future_sizes_and_send() {
    let mut slots = [Slot::new(A)];
    let mut c = Controller::new(&mut slots, CFG).unwrap();
    let mem = HostDma::new([0; 100], BusAddr(4096));
    {
        let f = c.collect(&NopHal, &mem, || Ok(100));
        hw::testing::assert_send(&f);
        println!("collect {}", size_of_val(&f));
    }
    {
        let f = stable(&NopHal, &mem, 3, Wait::Stable, CFG.stable);
        hw::testing::assert_send(&f);
        println!("stable {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn item_extents(offset:usize,len:usize,size:usize){
        let b=Binding{offset,len,..A};
        prop_assert_eq!(b.fits(size),len>=32&&offset.checked_add(len).is_some_and(|v|v<=size));
    }
    #[test]
    fn publication_at_non_aligned_offsets(offset in 0..=31usize,count:u32,total in 0u64..100_000){
        let s=world();
        let mem=s.alloc(64,64);
        let m=Model::new(mem.bus_addr(),100);
        let record=Record{count,accumulated:total,..FIRST};
        m.write(&s,offset,record);
        prop_assert_eq!(s.run(stable(&s,&mem,offset,Wait::Stable,CFG.stable)),Ok(Some(record)));
    }
}
