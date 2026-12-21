//! Clock votes, interrupted transitions and shared limits.
use clock::{Ceiling, Manager, Provider};
use gs_cooling::{Controller, Error, Fault, Invalid, State};
use gs_cooling_model::{Injection, LINKS, Model, ModelConfig, config};
use hw::{Kind, NopHal, hal::block_on};
use proptest::prelude::*;
use thermal::{Connection, Cooling};
fn run<F: Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected yield"))
}
#[test]
fn lifecycle() {
    let h = NopHal;
    let mut dev = Controller::new(config());
    let mut m = Model::new(ModelConfig::default());
    let mut b = Connection {
        provider: &mut m,
        bus: &mut (),
    };
    assert_eq!(run(dev.cool(&mut b, &h, 0)), Err(Invalid::State.into()));
    dev.start(&h).unwrap();
    assert_eq!(dev.start(&h), Err(Invalid::State.into()));
    assert_eq!(run(dev.cool(&mut b, &h, 3)), Err(Invalid::Level.into()));
    assert_eq!(b.provider.attempts(), []);
    for state in [1, 2, 2, 1, 0] {
        run(dev.cool(&mut b, &h, state)).unwrap();
        assert_eq!(dev.current(), state);
        assert_eq!(b.provider.caps(), config().caps(state).unwrap());
    }
    assert!(
        b.provider
            .attempts()
            .iter()
            .map(|v| v.0)
            .eq([0, 1, 2, 0, 1, 2, 2, 1, 0, 2, 1, 0])
    );
    run(dev.stop(&mut b, &h)).unwrap();
    assert_eq!(dev.state(), State::Stopped);
    dev.start(&h).unwrap();
    b.provider.vanish();
    assert_eq!(run(dev.cool(&mut b, &h, 1)), Err(Error::Gone));
}
#[test]
fn validate() {
    let mut cfg = config();
    cfg.cpu = 2;
    assert_eq!(cfg.validate(), Err(Invalid::Clocks.into()));
    cfg.cpu = 0;
    let mut link = cfg.link.unwrap();
    let mut reversed = LINKS;
    reversed.swap(0, 1);
    for rows in [&[][..], &LINKS[..1], &reversed] {
        link.rows = rows;
        cfg.link = Some(link);
        assert_eq!(cfg.validate(), Err(Invalid::Table.into()));
    }
}
#[test]
fn rollback() {
    let h = NopHal;
    for (from, to) in [(0, 2), (1, 2), (2, 1), (2, 0)] {
        for step in 0..3 {
            for lost in [false, true] {
                let mut m = Model::new(ModelConfig::default());
                let mut dev = Controller::new(config());
                dev.start(&h).unwrap();
                let mut mgr = Manager::<u8, 4, Ceiling>::new();
                run(dev.cool(
                    &mut Connection {
                        provider: &mut mgr.port(&mut m, 0),
                        bus: &mut (),
                    },
                    &h,
                    from,
                ))
                .unwrap();
                let i = m.attempts().len() + step;
                m.inject(if lost {
                    Injection::Lost(i)
                } else {
                    Injection::Reject(i)
                });
                // The clock manager wraps failed requests as a provider fault.
                let kind = Kind::Device;
                assert_eq!(
                    run(dev.cool(
                        &mut Connection {
                            provider: &mut mgr.port(&mut m, 0),
                            bus: &mut ()
                        },
                        &h,
                        to
                    )),
                    Err(Fault::Bus(kind).into())
                );
                assert_eq!(dev.current(), from);
                assert_eq!(dev.state(), State::Changing);
                run(mgr.recover(&mut m, &mut (), &h)).unwrap();
                run(dev.restore(
                    &mut Connection {
                        provider: &mut mgr.port(&mut m, 0),
                        bus: &mut (),
                    },
                    &h,
                ))
                .unwrap();
                assert_eq!(m.caps(), config().caps(from).unwrap());
                assert_eq!(dev.state(), State::Running);
            }
        }
    }
}
#[test]
fn sharing() {
    let h = NopHal;
    let mut m = Model::new(ModelConfig::default());
    let mut dev = Controller::new(config());
    dev.start(&h).unwrap();
    let mut mgr = Manager::<u8, 4, Ceiling>::new();
    let slow = Ceiling::from_khz(710_000);
    run(mgr.port(&mut m, 11).request(&mut (), &h, 0, slow)).unwrap();
    let mut b = Connection {
        provider: &mut mgr.port(&mut m, 13),
        bus: &mut (),
    };
    run(dev.cool(&mut b, &h, 2)).unwrap();
    assert_eq!(mgr.demand(0), Ceiling::from_khz(500_000));
    run(dev.stop(
        &mut Connection {
            provider: &mut mgr.port(&mut m, 13),
            bus: &mut (),
        },
        &h,
    ))
    .unwrap();
    assert_eq!(m.caps(), [slow, Ceiling::Unbounded, Ceiling::Unbounded]);
}
#[test]
fn futures() {
    let h = NopHal;
    let mut model = Model::new(ModelConfig::default());
    let mut b = Connection {
        provider: &mut model,
        bus: &mut (),
    };
    let mut dev = Controller::new(config());
    {
        let f = dev.cool(&mut b, &h, 2);
        hw::testing::assert_send(&f);
        println!("cool {}", size_of_val(&f));
    }
    {
        let f = dev.restore(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = dev.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn linked(states in proptest::collection::vec(0..3u32,0..20)){
        let mut m=Model::new(ModelConfig::default());
        let mut dev=Controller::new(config());
        dev.start(&NopHal).unwrap();
        for state in states{
            run(dev.cool(&mut Connection{provider:&mut m,bus:&mut ()},&NopHal,state)).unwrap();
            let expect=match state{0=>[0,0,0],1=>[1_000_000,900_000,750_000],_=>[500_000,650_000,400_000]};
            prop_assert_eq!(m.caps(),expect.map(Ceiling::from_khz));
        }
    }
}
