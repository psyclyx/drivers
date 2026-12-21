//! Binding, speed changes, provider interruption and recovery.
use exynos_etr_miu::{
    Config, Controller, Error, Fault, Function, Invalid, Ports, Request, Resource, State,
    Unsupported, Wait,
    wire::{TRANSFER, USB2_BYTES, USB3_BYTES},
};
use exynos_etr_miu_model::{Injection, Model, resources};
use hw::{
    Bound, BusAddr, NopHal, Segment,
    testing::ZeroMmio,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, Interruption, Sim};
use usb::Speed;
fn config() -> Config {
    Config::gs101(
        Segment::new(BusAddr(0x000c_1000_0000), 0x1_0000),
        Function {
            interface: 3,
            endpoint: 2,
        },
    )
}
fn sim() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
#[test]
fn assignment() {
    let mut cfg = config();
    assert_eq!(
        cfg.ports.words(),
        Ok([0, 0x18, 0x1_0000, 0x15, 0x8000_0000, 0x18, 0, 0x81])
    );
    let s = sim();
    for endpoint in [0, 16, 0x82] {
        cfg.function.endpoint = endpoint;
        assert_eq!(
            Controller::new(s.mmio(), cfg).err(),
            Some(Invalid::Endpoint.into())
        );
    }
    for (addr, n) in [(0, 0), (0x1000, 15), (2, 48), (u64::MAX - 15, 32)] {
        cfg = config();
        cfg.sink = Segment::new(BusAddr(addr), n);
        assert_eq!(
            Controller::new(s.mmio(), cfg).err(),
            Some(Invalid::Sink.into())
        );
    }
    for (data, rom) in [
        (1, 0x1000),
        (0x1000, 0x1_0002),
        (0x1000, 0x1000),
        (0x1000, 0xff0),
        (0x1000, 0x1010),
        (0x1000, u64::MAX - 15),
        (u64::MAX - 3, 0),
    ] {
        let ports = Ports {
            data: BusAddr(data),
            descriptors: BusAddr(rom),
        };
        assert_eq!(ports.words(), Err(Invalid::Port.into()));
    }
    for n in [0, 1_000_001] {
        cfg = config();
        cfg.retries.pulses = n;
        assert_eq!(
            Controller::new(s.mmio(), cfg).err(),
            Some(Invalid::Pace.into())
        );
    }
    cfg = config();
    cfg.timeouts.drain = Bound::new(ms(1), us(0));
    assert_eq!(
        Controller::new(s.mmio(), cfg).err(),
        Some(Invalid::Pace.into())
    );
    assert_eq!(s.records().len(), 0);
}
#[test]
fn usb_function() {
    let f = config().function;
    let mut out = [0xa5; USB3_BYTES + 1];
    assert_eq!(
        f.descriptors(Speed::Low, &mut out),
        Err(Unsupported::LowSpeed.into())
    );
    for (speed, packet, size) in [
        (Speed::Full, 64u16, USB2_BYTES),
        (Speed::High, 512, USB2_BYTES),
        (Speed::Super, 1024, USB3_BYTES),
        (Speed::SuperPlus, 1024, USB3_BYTES),
    ] {
        out.fill(0xa5);
        assert_eq!(
            f.descriptors(speed, &mut out[..size - 1]),
            Err(Invalid::Output.into())
        );
        assert_eq!(out, [0xa5; USB3_BYTES + 1]);
        assert_eq!(f.descriptors(speed, &mut out), Ok(size));
        assert_eq!(
            &out[..18],
            &[
                9, 4, 3, 0, 0, 0xff, 0x56, 1, 0, 9, 4, 3, 1, 1, 0xff, 0x56, 1, 0
            ]
        );
        assert_eq!(&out[18..22], &[7, 5, 0x82, 2]);
        assert_eq!(&out[22..24], &packet.to_le_bytes());
        assert_eq!(out[24], 0);
        if size == USB3_BYTES {
            assert_eq!(&out[25..size], &[6, 0x30, 0, 0, 0, 0]);
        }
        assert_eq!(out[size], 0xa5);
    }
}
#[test]
fn alt_settings() {
    let s = sim();
    let mut op = resources(&s);
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    assert_eq!(c.alt(), None);
    assert_eq!(c.idle(), Err(Invalid::State.into()));
    s.run(c.bind(&s, &mut op)).unwrap();
    assert_eq!(c.alt(), Some(0));
    assert_eq!(s.run(c.bind(&s, &mut op)), Err(Invalid::State.into()));
    for (iface, alt) in [(2, 1), (3, 2)] {
        assert_eq!(
            s.run(c.set_alt(&s, &mut op, iface, alt, Speed::High)),
            Err(Invalid::Alternate.into())
        );
    }
    for speed in [Speed::High, Speed::Super] {
        s.run(c.set_alt(&s, &mut op, 3, 1, speed)).unwrap();
        s.run(c.set_alt(&s, &mut op, 3, 1, speed)).unwrap();
        assert_eq!(c.alt(), Some(1));
        assert_eq!(s.run(c.drain(&s)), Err(Invalid::State.into()));
        assert_eq!(c.reprogram(&s), Err(Invalid::State.into()));
        assert_eq!(
            s.run(c.set_alt(&s, &mut op, 3, 1, Speed::Full)),
            Err(Invalid::State.into())
        );
        s.with_device(|d, _| {
            assert_eq!(d.endpoint().unwrap().physical, 5);
            assert_eq!(d.rom(), Ports::GS101.words().unwrap());
        });
        s.run(c.set_alt(&s, &mut op, 3, 0, speed)).unwrap();
        s.with_device(|d, _| assert_eq!(d.rom()[3], 0x14));
    }
    assert_eq!(s.run(c.drain(&s)), Ok(2));
    assert_eq!(s.run(c.drain(&s)), Ok(0));
    s.run(c.stop(&s, &mut op)).unwrap();
    s.run(c.stop(&s, &mut op)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|d, _| {
        assert!(d.valid() && d.released());
        assert_eq!(d.requests().len(), 8);
    });
}
#[test]
fn drain_limits_and_retry() {
    for timed_out in [true, false] {
        let s = sim();
        let mut cfg = config();
        cfg.timeouts.drain = Bound::new(us(3), us(1));
        cfg.retries.pulses = if timed_out { 5 } else { 2 };
        let mut op = resources(&s);
        let mut c = Controller::new(s.mmio(), cfg).unwrap();
        s.run(c.bind(&s, &mut op)).unwrap();
        s.with_device(|d, _| d.inject(Injection::Stuck(true)));
        let e = s.run(c.stop(&s, &mut op)).unwrap_err();
        if timed_out {
            assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Idle,
                    ..
                }
            ));
        } else {
            assert_eq!(e, Fault::Pulses.into());
        }
        assert_eq!(c.state(), State::Stopping);
        s.with_device(|d, _| {
            assert!(!d.released());
            assert_eq!(d.pulses(), if timed_out { 3 } else { 2 });
            d.inject(Injection::Stuck(false));
        });
        s.run(c.stop(&s, &mut op)).unwrap();
        s.with_device(|m, _| assert!(m.valid() && m.released()));
    }
}
#[test]
fn refuse_endpoint_and_release() {
    let s = sim();
    let cfg = config();
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    let mut op = resources(&s);
    s.run(c.bind(&s, &mut op)).unwrap();
    let target = Resource::Endpoint(cfg.function.link(Speed::Super, cfg.ports).unwrap());
    s.with_device(|d, _| {
        d.inject(Injection::Refuse(Request {
            target,
            enable: true,
        }));
    });
    assert_eq!(
        s.run(c.set_alt(&s, &mut op, 3, 1, Speed::Super)),
        Err(Fault::Resource {
            target,
            enable: true
        }
        .into())
    );
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s, &mut op)).unwrap();
    s.run(c.bind(&s, &mut op)).unwrap();
    s.run(c.set_alt(&s, &mut op, 3, 1, Speed::Super)).unwrap();
    for resource in [target, Resource::Trace(cfg.sink), Resource::Access] {
        s.with_device(|d, _| {
            d.inject(Injection::Refuse(Request {
                target: resource,
                enable: false,
            }));
        });
        assert_eq!(
            s.run(c.stop(&s, &mut op)),
            Err(Fault::Resource {
                target: resource,
                enable: false
            }
            .into())
        );
    }
    s.run(c.stop(&s, &mut op)).unwrap();
    s.with_device(|d, _| assert!(d.valid() && d.released()));
}
#[test]
fn cancel_drain_then_isolate() {
    let s = sim();
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    let mut op = resources(&s);
    s.run(c.bind(&s, &mut op)).unwrap();
    assert!(s.run_within(us(1), c.stop(&s, &mut op)).is_none());
    assert_eq!(c.state(), State::Stopping);
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(c.stop(&s, &mut op)), Err(Error::Gone));
    s.with_device(|d, _| d.isolate());
    s.run(c.after_isolation(&s, &mut op)).unwrap();
    s.with_device(|d, _| assert!(d.valid() && d.released()));
}
fn interrupt(nth: usize) -> usize {
    let s = sim();
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    let mut cut = Interruption::new(nth);
    let mut op = async |r: Request| cut.around(|| s.with_device(|m, _| m.apply(r))).await;
    let result = s.run_within(ms(5), async {
        c.bind(&s, &mut op).await.unwrap();
        for alt in [1, 0, 1] {
            c.set_alt(&s, &mut op, 3, alt, Speed::High).await.unwrap();
        }
        c.stop(&s, &mut op).await.unwrap();
    });
    assert_eq!(result.is_none(), nth != 0);
    assert_eq!(cut.hit(), nth != 0);
    s.run(c.stop(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| assert!(m.released() && m.valid(), "nth {nth}: {:?}", m.requests()));
    cut.count()
}
#[test]
fn provider_boundaries() {
    let count = interrupt(0);
    assert_eq!(count, 16);
    for nth in 1..=count {
        interrupt(nth);
    }
}
#[test]
fn control_futures() {
    let mut c = Controller::new(ZeroMmio, config()).unwrap();
    let h = NopHal::new();
    let mut op = async |_: Request| true;
    {
        let f = c.bind(&h, &mut op);
        hw::testing::assert_send(&f);
        println!("bind {}", size_of_val(&f));
    }
    {
        let f = c.set_alt(&h, &mut op, 3, 1, Speed::Super);
        hw::testing::assert_send(&f);
        println!("set_alt {}", size_of_val(&f));
    }
    {
        let f = c.drain(&h);
        hw::testing::assert_send(&f);
        println!("drain {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h, &mut op);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.after_isolation(&h, &mut op);
        hw::testing::assert_send(&f);
        println!("isolated {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn addresses(data in any::<u64>(),rom in any::<u64>()){
        let ports=Ports{data:BusAddr(data&!3),descriptors:BusAddr(rom&!15)};
        if let Ok(w)=ports.words(){
            prop_assert_eq!(u64::from(w[0])|(u64::from(w[1])<<32),ports.data.0);
            prop_assert_eq!(u64::from(w[4])|(u64::from(w[5])<<32),ports.descriptors.0);
            prop_assert!(ports.data.0+u64::from(TRANSFER)<=ports.descriptors.0||ports.descriptors.0+32<=ports.data.0);
        }
    }
}
