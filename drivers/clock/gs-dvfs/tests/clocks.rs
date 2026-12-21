//! Exercise minimum rates, sharing and changes to the permitted range.
use clock::{Ceiling, Demand, Provider};
use gs_dvfs::{
    Controller, Error, Invalid,
    clocks::{Clocks, Output, minimum},
};
use gs_dvfs_model::{Plugin, domain};
use hw::NopHal;
use proptest::prelude::*;
fn run<F: core::future::Future>(f: F) -> F::Output {
    hw::hal::block_on(f, || panic!("unexpected wait"))
}

#[test]
fn floors() {
    let mut plugin = Plugin::default();
    let mut a = Controller::new(domain(0), true);
    let mut b = Controller::new(domain(1), false);
    assert!(Output::new(&mut b, 0, 750_000).is_err());
    run(a.start(&mut plugin, &NopHal)).unwrap();
    run(b.start(&mut plugin, &NopHal)).unwrap();
    assert!(Output::new(&mut a, 500_001, 999_999).is_err());
    let mut outputs = [
        Output::new(&mut a, 500_001, u32::MAX).unwrap(),
        Output::new(&mut b, 0, 750_000).unwrap(),
    ];
    assert_eq!(outputs[0].resolve(Demand::Gate).unwrap().khz, 1_000_000);
    let mut clocks = Clocks::new(&mut outputs).unwrap();
    let mut manager = clock::Manager::<_, 3>::new();
    for (client, id, demand, want) in [
        (1, 0, Demand::Rate(1_000_000_001), 1_500_000),
        (2, 0, Demand::Rate(500_000), 1_500_000),
        (2, 1, Demand::Rate(375_000_001), 750_000),
        (1, 0, Demand::Off, 1_000_000),
        (2, 1, Demand::Off, 375_000),
    ] {
        run(manager
            .port(&mut clocks, client)
            .request(&mut plugin, &NopHal, id, demand))
        .unwrap();
        assert_eq!(plugin.running[usize::from(id)], want);
    }
    assert_eq!(
        run(clocks.request(&mut plugin, &NopHal, 1, Demand::Rate(750_000_001))),
        Err(Error::Invalid(Invalid::Frequency))
    );
    assert_eq!(
        run(clocks.request(&mut plugin, &NopHal, 7, Demand::Gate)),
        Err(Error::Invalid(Invalid::Domain))
    );
    gs_acpm_model::with_queue::<4>(|mut queue| {
        let f = clocks.request(&mut queue, &NopHal, 0, Demand::Gate);
        hw::testing::assert_send(&f);
        println!("clock {}", size_of_val(&f));
    });
}
#[test]
fn duplicate() {
    let mut plugin = Plugin::default();
    let mut a = Controller::new(domain(0), false);
    let mut b = Controller::new(domain(0), true);
    run(a.start(&mut plugin, &NopHal)).unwrap();
    run(b.start(&mut plugin, &NopHal)).unwrap();
    let mut outputs = [
        Output::new(&mut a, 0, u32::MAX).unwrap(),
        Output::new(&mut b, 0, u32::MAX).unwrap(),
    ];
    assert!(Clocks::new(&mut outputs).is_err());
    b.request(&mut plugin, 500_000).unwrap();
    assert!(Output::new(&mut b, 0, u32::MAX).is_err());
}

proptest! {
    #[test]
    fn rates(hz in prop_oneof![any::<u64>(),0..=(u64::from(u32::MAX)*1000)]){
        let want=u32::try_from(hz/1000+u64::from(hz%1000!=0)).ok().filter(|n|*n>0);
        prop_assert_eq!(minimum(Demand::Rate(hz)).ok(),want);
    }
}

#[test]
fn cap_and_remove() {
    use gs_dvfs_model::{Injection, ModelConfig};
    let cfg = ModelConfig {
        constraints: false,
        ceiling: [700_000, u32::MAX],
    };
    let mut p = Plugin::new(cfg);
    assert_eq!(p.config(), cfg);
    let mut c = Controller::new(domain(0), false);
    assert_eq!(run(c.start(&mut p, &NopHal)), Ok(700_000));
    p.inject(Injection::Reject(3));
    assert!(run(c.rate(&mut p, &NopHal)).is_err());
    p.vanish();
    assert_eq!(run(c.rate(&mut p, &NopHal)), Err(Error::Gone));
}

#[test]
fn concurrent_caps() {
    let mut b = Plugin::default();
    let mut ctrl = Controller::new(domain(0), false);
    run(ctrl.start(&mut b, &NopHal)).unwrap();
    let mut out = [Output::new(&mut ctrl, 0, u32::MAX).unwrap()];
    let mut caps = clock::Manager::<u8, 2, Ceiling>::new();
    let mut clocks = Clocks::new(&mut out).unwrap();
    run(caps
        .port(&mut clocks, 0)
        .request(&mut b, &NopHal, 0, Ceiling::Rate(999_999_999)))
    .unwrap();
    assert_eq!(b.running[0], 500_000);
    run(caps
        .port(&mut clocks, 1)
        .request(&mut b, &NopHal, 0, Ceiling::Rate(1_000_000_000)))
    .unwrap();
    run(clocks.request(&mut b, &NopHal, 0, Demand::Rate(1_100_000_000))).unwrap();
    assert_eq!(b.running[0], 500_000);
    run(caps
        .port(&mut clocks, 0)
        .request(&mut b, &NopHal, 0, Ceiling::Unbounded))
    .unwrap();
    assert_eq!(b.running[0], 1_000_000);
    run(caps
        .port(&mut clocks, 1)
        .request(&mut b, &NopHal, 0, Ceiling::Unbounded))
    .unwrap();
    assert_eq!(b.running[0], 1_500_000);
    gs_acpm_model::with_queue::<4>(|mut queue| {
        let f = clocks.request(&mut queue, &NopHal, 0, Ceiling::Rate(500_000_000));
        hw::testing::assert_send(&f);
        println!("cap {}", size_of_val(&f));
    });
}
#[test]
fn restore_after_first_cap() {
    let mut b = Plugin::default();
    let mut ctrl = Controller::new(domain(0), false);
    run(ctrl.start(&mut b, &NopHal)).unwrap();
    let mut out = [Output::new(&mut ctrl, 0, u32::MAX).unwrap()];
    {
        let mut c = Clocks::new(&mut out).unwrap();
        let n = b.log.len();
        assert_eq!(
            run(c.request(&mut b, &NopHal, 0, Ceiling::Rate(499_999_999))),
            Err(Error::Invalid(Invalid::Frequency))
        );
        assert_eq!(n, b.log.len());
        run(c.request(&mut b, &NopHal, 0, Ceiling::Rate(500_000_000))).unwrap();
        assert_eq!(b.running[0], 500_000);
        b.reject = Some(3);
        assert!(run(c.request(&mut b, &NopHal, 0, Ceiling::Unbounded)).is_err());
        run(c.request(&mut b, &NopHal, 0, Demand::Rate(1_000_000_000))).unwrap();
        assert_eq!(b.running[0], 500_000);
        run(c.request(&mut b, &NopHal, 0, Ceiling::Unbounded)).unwrap();
        assert_eq!(b.running[0], 1_000_000);
    }
    assert_eq!(out[0].target().unwrap().khz, 1_000_000);
    assert_eq!(out[0].limit(), Ceiling::Unbounded);
}
