//! Bandwidth tables, partial failures and the Tensor firmware transport.
use clock::Demand;
use clock_model::Model;
use core::pin::pin;
use exynos_bts::{
    Bandwidth, Error, Governor, Invalid, Latency, Plan,
    vote::{Client, Fabric, Level, Topology, calculate},
};
use hw::{Kind, NopHal, exec::step, hal::block_on, time::us};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const MAIN: Client = Client {
    fabric: Fabric::Nocl2aa,
    width: 16,
    realtime: false,
};
const RT: Client = Client {
    fabric: Fabric::Nocl2ab,
    width: 32,
    realtime: true,
};
const TOP: Topology<'static, u8> = Topology {
    mif: 0,
    internal: 1,
    levels: &[],
    noc: true,
};
const CURVE: &[Level] = &[
    Level {
        bus1: 800_000,
        internal: 650_000,
    },
    Level {
        bus1: 425_000,
        internal: 475_000,
    },
    Level {
        bus1: 160_000,
        internal: 175_000,
    },
];
const A: Bandwidth = Bandwidth {
    read: 8_320_000_000,
    write: 0,
    peak: 4_160_000_000,
    rt: 7_000_000_000,
};
const FULL: Plan = Plan {
    mif: 800_000,
    internal: 400_000,
    bus1: 400_000,
    selected: 400_000,
};
fn run<F: Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
#[test]
fn networks() {
    assert_eq!(calculate(&TOP, [(MAIN, A)]), Ok(FULL));
    let t = Topology {
        levels: CURVE,
        ..TOP
    };
    let rt = Bandwidth {
        read: 0,
        write: 1_040_000_000,
        rt: 6_400_000_000,
        ..A
    };
    let p = calculate(&t, [(MAIN, A), (RT, rt)]).unwrap();
    assert_eq!(
        p,
        Plan {
            mif: 1_000_000,
            internal: 475_000,
            bus1: 400_000,
            selected: 425_000
        }
    );
    assert_eq!(
        p.latency(700),
        Latency {
            bus1_mhz: 425,
            ns: 700
        }
    );
    assert_eq!(
        calculate(&t, [(RT, Bandwidth::OFF)]).unwrap().internal,
        175_000
    );
    let both = calculate(&TOP, [(MAIN, A), (MAIN, A), (MAIN, A), (MAIN, A)]).unwrap();
    assert_eq!(both.bus1, 800_000);
    let split = calculate(&TOP, [(MAIN, A), (MAIN, A), (RT, A), (RT, A)]).unwrap();
    assert_eq!(split.bus1, 400_000);
    let core = Client {
        fabric: Fabric::Nocl1a,
        ..MAIN
    };
    assert_eq!(calculate(&TOP, [(core, A)]).unwrap().internal, 400_000);
    assert_eq!(calculate(&TOP, [(core, A)]).unwrap().bus1, 0);
    let classic = Topology { noc: false, ..TOP };
    assert_eq!(calculate(&classic, [(core, A)]), Ok(FULL));
    assert_eq!(
        calculate(&t, [(core, Bandwidth { peak: 0, ..A })]),
        Err(Error::Invalid(Invalid::Bandwidth))
    );
    assert_eq!(
        calculate(
            &t,
            [(
                core,
                Bandwidth {
                    write: u64::MAX,
                    ..A
                }
            )]
        ),
        Err(Error::Invalid(Invalid::Range))
    );
    assert!(
        Governor::new(
            Topology {
                levels: &[CURVE[1], CURVE[0]],
                ..TOP
            },
            [MAIN]
        )
        .is_err()
    );
    assert!(Governor::new(TOP, [Client { width: 0, ..MAIN }]).is_err());
    assert!(Governor::new(Topology { mif: 1, ..TOP }, [MAIN]).is_err());
}
#[test]
fn firmware() {
    use gs_dvfs::{
        Controller,
        clocks::{Clocks, Output},
    };
    use gs_dvfs_model::{Plugin, domain};
    use interconnect::Path;
    let mut g = Governor::new(TOP, [MAIN]).unwrap();
    let mut fw = Plugin::default();
    let mut mif = Controller::new(domain(0), false);
    let mut internal = Controller::new(domain(1), false);
    run(mif.start(&mut fw, &NopHal)).unwrap();
    run(internal.start(&mut fw, &NopHal)).unwrap();
    let mut domains = [
        Output::new(&mut mif, 0, u32::MAX).unwrap(),
        Output::new(&mut internal, 0, u32::MAX).unwrap(),
    ];
    let mut p = Clocks::new(&mut domains).unwrap();
    let mut manager = clock::Manager::<_, 2>::new();
    let mut port = manager.port(&mut p, 7);
    run(g.port(&mut port, 0).request(&mut fw, &NopHal, A)).unwrap();
    assert_eq!(g.plan(), FULL);
    assert_eq!(g.bandwidth(0), Some(A));
    assert_eq!(fw.running, [1_000_000, 750_000]);
    let large = Bandwidth {
        peak: A.peak * 2,
        ..A
    };
    assert!(run(g.port(&mut port, 0).request(&mut fw, &NopHal, large)).is_err());
    assert_eq!(g.bandwidth(0), Some(A));
    assert_eq!(g.plan(), FULL);
    run(manager.recover(&mut p, &mut fw, &NopHal)).unwrap();
    run(g.restore(&mut manager.port(&mut p, 7), &mut fw, &NopHal)).unwrap();
    run(g.stop(&mut manager.port(&mut p, 7), &mut fw, &NopHal)).unwrap();
    assert_eq!(fw.running, [500_000, 375_000]);
    assert_eq!(g.plan(), Plan::OFF);
}
#[test]
fn failure() {
    let mut g = Governor::new(TOP, [MAIN]).unwrap();
    let mut p = Model {
        fail: Some((1, Kind::Gone)),
        ..Model::default()
    };
    assert_eq!(run(g.set(&mut p, &mut (), &NopHal, 0, A)), Err(Error::Gone));
    assert_eq!(g.pending(), Some(FULL));
    assert_eq!(g.bandwidth(0), Some(Bandwidth::OFF));
    assert!(run(g.set(&mut p, &mut (), &NopHal, 0, A)).is_err());
    run(g.restore(&mut p, &mut (), &NopHal)).unwrap();
    assert_eq!(
        p.attempts,
        [
            (0, Demand::Rate(800_000_000)),
            (1, Demand::Rate(400_000_000)),
            (1, Demand::Off),
            (0, Demand::Off)
        ]
    );
    run(g.set(&mut p, &mut (), &NopHal, 0, A)).unwrap();
    run(g.set(&mut p, &mut (), &NopHal, 0, A)).unwrap();
    assert_eq!(p.attempts.len(), 6);
    p.fail = Some((7, Kind::Gone));
    assert!(run(g.stop(&mut p, &mut (), &NopHal)).is_err());
    assert_eq!(g.plan(), FULL);
    run(g.restore(&mut p, &mut (), &NopHal)).unwrap();
    assert_eq!(&p.attempts[8..], &p.attempts[..2]);
}
#[test]
fn cancelled() {
    let s = Sim::new(FlatRegs::new(8), DMA_BASE);
    let mut p = Model {
        delay: us(4),
        ..Model::default()
    };
    let mut governor = Governor::new(TOP, [MAIN]).unwrap();
    let b = &mut ();
    {
        let mut future = pin!(governor.set(&mut p, b, &s, 0, A));
        assert!(step(future.as_mut()).is_pending());
        s.advance(us(4));
        assert!(step(future.as_mut()).is_pending());
    }
    assert_eq!(p.attempts.len(), 2);
    assert_eq!(governor.plan(), Plan::OFF);
    assert_eq!(governor.pending(), Some(FULL));
    s.run(governor.restore(&mut p, b, &s)).unwrap();
    assert_eq!(governor.pending(), None);
    assert_eq!(p.attempts.len(), 4);
}
#[test]
fn send() {
    let mut p = Model::default();
    let mut g = Governor::new(TOP, [MAIN]).unwrap();
    let b = &mut ();
    {
        let f = g.set(&mut p, b, &NopHal, 0, A);
        hw::testing::assert_send(&f);
        println!("set {}", size_of_val(&f));
    }
    {
        let f = g.restore(&mut p, b, &NopHal);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = g.stop(&mut p, b, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn mapping(demand:u32){
        let t=Topology{levels:CURVE,..TOP};
        let expected=if demand>425_000{CURVE[0]}else if demand>160_000{CURVE[1]}else{CURVE[2]};
        prop_assert_eq!(t.lookup(demand),expected);
    }
    #[test]
    fn aggregate(r in 1u64..80_000_000,w in 0u64..80_000_000,p in 1u64..80_000_000,rt in 0u64..80_000_000){
        let b=Bandwidth{read:r*1000,write:w*1000,peak:p*1000,rt:rt*1000};
        let got=calculate(&TOP,[(RT,b)]).unwrap();
        let mif=((r+w)/16*100/65).max(rt/16*100/40);
        let bus1=(p/32).max(w.max(r)/64)*100/65;
        prop_assert_eq!(u64::from(got.mif),mif);
        prop_assert_eq!(u64::from(got.bus1),bus1);
        prop_assert_eq!(got.internal,got.bus1);
    }
}
