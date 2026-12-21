//! Storage provisioning and failure recovery.
use hw::Mmio;
use qcom_hwkm::{Config, Controller, Master, Profile, Wrapped};
use qcom_hwkm_model::{ICE_BASE, Model, ModelConfig, SLAVE_BASE};
use sim::{DMA_BASE, Sim};
fn profile() -> Profile {
    let host = Sim::new(
        qcom_ice_model::IceModel::new(qcom_ice_model::ModelConfig::default()),
        DMA_BASE,
    );
    Profile::discover(&host.mmio().window(qcom_ice_model::HOST)).unwrap()
}
use hw::{Bound, time::us};
use qcom_hwkm::{Access, Binding, Error, Fault, Invalid, State, Timeouts, Wait, wire::Operation};
use qcom_hwkm_model::Injection;
use sim::trace;
const SHORT: Bound = Bound::new(us(9), us(1));
const CFG: Config = Config {
    timeouts: Timeouts {
        boot: SHORT,
        fifo: SHORT,
        complete: SHORT,
    },
    ..Config::HOLI
};
fn key() -> Wrapped<'static> {
    Wrapped::parse(&[0; 68]).unwrap()
}
type Handle<'a, M> = hw::Window<&'a M>;
fn setup<M: Mmio>(m: &M) -> (Master<Handle<'_, M>>, Controller<Handle<'_, M>>) {
    (
        Master::new(m.window(0)),
        Controller::new(m.window(SLAVE_BASE), m.window(ICE_BASE), profile(), CFG),
    )
}
fn sim() -> Sim<Model> {
    Sim::new(Model::new(ModelConfig::default()), DMA_BASE)
}
fn inject(s: &Sim<Model>, i: Injection) {
    s.with_device(|d, _| d.inject(i));
}
fn clean(s: &Sim<Model>, pair: u8) {
    s.with_device(|d, _| {
        assert_eq!(d.violations(), 0);
        assert!(!d.valid(140) && !d.valid(141));
        assert_eq!(d.lut(pair), Some(0));
        assert!(!d.valid(10 + 2 * pair) && !d.valid(11 + 2 * pair));
        assert!(!d.receiving());
    });
}
#[test]
fn lifecycle() {
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    let p = profile();
    s.with_device(|d, _| {
        d.preload(true, &[u32::MAX, 5]);
        d.preload(false, &[1, 2, 3]);
    });
    let detected = s.run(c.start(&mut master, &s)).unwrap();
    assert_eq!(c.detected(), Some(detected));
    assert_eq!((detected.transport, detected.slots), (1, 16));
    assert_eq!(
        s.with_device(|d, _| d.permissions()),
        [0xffff_fc00, 0x3ff, 0, 0, 0x43000]
    );
    let binding = p.binding(0, 4096).unwrap();
    let mut bytes = [0_u8; 100];
    bytes[..32].fill(0xfe);
    for (i, v) in bytes[32..99].iter_mut().enumerate() {
        *v = i as u8;
    }
    let wrapped = Wrapped::parse(&bytes).unwrap();
    s.run(c.program(&s, binding, &wrapped)).unwrap();
    let cmd: Vec<u32> = trace::writes(&s.trace(), SLAVE_BASE + 0x201c)
        .into_iter()
        .map(|(_, v)| v as u32)
        .collect();
    assert_eq!(cmd[2], 0x9812_5184);
    assert_eq!(cmd[3], 0x0302_0100);
    assert_eq!(cmd[19], 0x0042_4140);
    assert_eq!(cmd[21], 0x1020_0145);
    assert_eq!(
        &cmd[23..29],
        &[0x39b1_8141, 0x4300_8250, 2, 0x2000, 0, 0x4000]
    );
    assert_eq!(
        cmd[29..35],
        [
            0x6e65_2065,
            0x696e_6c69,
            0x7074_696f,
            0x6e63_7279,
            0x7900_0000,
            0x6e20_6b65
        ]
    );
    assert!(c.live(0));
    s.with_device(|d, _| {
        assert_eq!(d.lut(0), Some(0x8000_0108));
        assert!(d.valid(10) && d.valid(11) && !d.valid(140));
        assert_eq!(d.commands()[0].pack(), Some(0x1000_0147));
    });
    let mut out = [0; 32];
    s.clear_trace();
    s.run(c.derive_secret(&s, &wrapped, &mut out)).unwrap();
    assert_eq!(out, [0xfe; 32]);
    assert_eq!(s.trace(), [] as [sim::Access; 0]);
    s.run(c.program(&s, p.binding(0, 512).unwrap(), &key()))
        .unwrap();
    s.run(c.program(&s, p.binding(15, 4096).unwrap(), &key()))
        .unwrap();
    s.with_device(|d, _| assert_eq!(d.lut(0), Some(0x8000_0101)));
    s.run(c.evict(&s, 0)).unwrap();
    s.run(c.evict(&s, 0)).unwrap();
    assert!(!c.live(0) && c.live(15));
    clean(&s, 0);
    s.run(c.stop(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
    clean(&s, 15);
    assert_eq!(s.with_device(|d, _| d.permissions()), [0; 5]);
    assert_eq!(c.state(), State::Stopped);
    s.run(c.start(&mut master, &s)).unwrap();
}
#[test]
fn software_only() {
    let s = Sim::new(
        Model::new(ModelConfig {
            software: [0xff; 32],
            ..Default::default()
        }),
        DMA_BASE,
    );
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    s.run(c.start(&mut master, &s)).unwrap();
    let mut out = [0; 32];
    s.run(c.derive_secret(&s, &key(), &mut out)).unwrap();
    assert_eq!(out, [0xff; 32]);
    s.with_device(|d, _| {
        assert_eq!(d.commands()[4].pack(), Some(0x3931_91a1));
        assert_eq!(d.commands()[5].pack(), Some(0x6000_11a6));
    });
    clean(&s, 0);
    inject(&s, Injection::Policy);
    assert_eq!(
        s.run(c.derive_secret(&s, &key(), &mut out)),
        Err(Error::Device(Fault::Policy))
    );
    assert_eq!(out, [0; 32]);
    assert_eq!(c.state(), State::Ready);
    clean(&s, 0);
}
#[test]
fn validate_before_writes() {
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    let binding = profile().binding(2, 4096).unwrap();
    let mut out = [1; 32];
    assert!(s.run(c.derive_secret(&s, &key(), &mut out)).is_err());
    assert_eq!(out, [0; 32]);
    assert!(s.run(c.program(&s, binding, &key())).is_err());
    s.run(c.start(&mut master, &s)).unwrap();
    s.clear_trace();
    for bad in [
        Binding {
            size_mask: 3,
            ..binding
        },
        Binding {
            size_mask: 4,
            ..binding
        },
        Binding {
            capability: 0,
            ..binding
        },
        Binding {
            size_mask: 0,
            ..binding
        },
    ] {
        assert_eq!(
            s.run(c.program(&s, bad, &key())),
            Err(Error::Invalid(Invalid::Binding))
        );
    }
    assert_eq!(
        s.run(c.evict(&s, 16)),
        Err(Error::Invalid(Invalid::Slot(16)))
    );
    assert_eq!(
        s.run(c.evict(&s, u8::MAX)),
        Err(Error::Invalid(Invalid::Slot(u8::MAX)))
    );
    assert_eq!(s.trace(), [] as [sim::Access; 0]);
}
#[test]
fn firmware() {
    let permissions = [u32::MAX; 5];
    let s = Sim::new(
        Model::new(ModelConfig {
            permissions,
            ..Default::default()
        }),
        DMA_BASE,
    );
    let m = s.mmio();
    let mut master = Master::new(m.window(0));
    let mut c = Controller::new(
        m.window(SLAVE_BASE),
        m.window(ICE_BASE),
        profile(),
        Config {
            access: Access::Firmware,
            ..CFG
        },
    );
    s.run(c.start(&mut master, &s)).unwrap();
    s.run(c.program(&s, profile().binding(15, 512).unwrap(), &key()))
        .unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|d, _| d.permissions()), permissions);
    assert_eq!(
        trace::writes(&s.trace(), SLAVE_BASE + 0x5000),
        [] as [(sim::Width, u64); 0]
    );
}
#[test]
fn startup_retry() {
    for fault in [
        Injection::SelfTest,
        Injection::Boot,
        Injection::Full,
        Injection::Ignore(SLAVE_BASE + 0x1000),
        Injection::Reject(Operation::Transport, 123),
    ] {
        let s = sim();
        let m = s.mmio();
        let (mut master, mut c) = setup(&m);
        inject(&s, fault);
        let e = s.run(c.start(&mut master, &s)).unwrap_err();
        match fault {
            Injection::SelfTest => assert!(matches!(e, Error::Device(Fault::SelfTest(_)))),
            Injection::Ignore(_) => assert_eq!(e, Error::Device(Fault::Readback(0x1000))),
            Injection::Reject(_, _) => {
                assert_eq!(e, Error::Device(Fault::Status { op: 7, code: 123 }));
            }
            Injection::Boot => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Boot,
                    ..
                }
            )),
            _ => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Space,
                    ..
                }
            )),
        }
        clean(&s, 0);
        s.with_device(|d, _| d.clear_faults());
        s.run(c.stop(&s)).unwrap();
        s.run(c.start(&mut master, &s)).unwrap();
    }
}
#[test]
fn interrupted_broadcast() {
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    assert!(s.run_within(us(3), c.start(&mut master, &s)).is_none());
    assert!(master.outstanding());
    assert_eq!(c.state(), State::Starting);
    clean(&s, 0);
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&mut master, &s)).unwrap();
    assert!(!master.outstanding());
    clean(&s, 0);
}
#[test]
fn rejected_operation() {
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    s.run(c.start(&mut master, &s)).unwrap();
    let binding = profile().binding(2, 4096).unwrap();
    for op in [Operation::Unwrap, Operation::Clear, Operation::Derive] {
        s.run(c.program(&s, binding, &key())).unwrap();
        inject(&s, Injection::Reject(op, 0x321));
        assert_eq!(
            s.run(c.program(&s, binding, &key())),
            Err(Error::Device(Fault::Status {
                op: op as u8,
                code: 0x321
            }))
        );
        assert_eq!(c.state(), State::Ready);
        clean(&s, 2);
    }
    let mut out = [0x55; 32];
    inject(&s, Injection::Reject(Operation::ReadSoftware, 0x1000));
    assert_eq!(
        s.run(c.derive_secret(&s, &key(), &mut out)),
        Err(Error::Device(Fault::Status {
            op: 6,
            code: 0x1000
        }))
    );
    assert_eq!(out, [0; 32]);
    clean(&s, 2);
}
#[test]
fn cancel_and_recover() {
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    s.run(c.start(&mut master, &s)).unwrap();
    let binding = profile().binding(2, 4096).unwrap();
    for at in [1, 4, 7, 10, 13] {
        assert!(
            s.run_within(us(at), c.program(&s, binding, &key()))
                .is_none()
        );
        assert_eq!(c.state(), State::Changing);
        assert!(!c.live(2));
        assert_eq!(
            s.run(c.program(&s, binding, &key())),
            Err(Error::Invalid(Invalid::State))
        );
        s.run(c.recover(&s)).unwrap();
        clean(&s, 2);
    }
    for at in [1, 4, 7, 10, 13, 16, 19] {
        let mut out = [1; 32];
        assert!(
            s.run_within(us(at), c.derive_secret(&s, &key(), &mut out))
                .is_none()
        );
        assert_eq!(out, [0; 32]);
        s.run(c.recover(&s)).unwrap();
        clean(&s, 2);
    }
    s.run(c.program(&s, binding, &key())).unwrap();
    assert!(s.run_within(us(1), c.stop(&s)).is_none());
    s.run(c.stop(&s)).unwrap();
    clean(&s, 2);
}
#[test]
fn ambiguous_response() {
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    s.run(c.start(&mut master, &s)).unwrap();
    let binding = profile().binding(4, 512).unwrap();
    for fault in [Injection::Extra, Injection::Syndrome(7), Injection::Busy] {
        inject(&s, fault);
        let e = s.run(c.program(&s, binding, &key())).unwrap_err();
        match fault {
            Injection::Extra => assert!(matches!(e, Error::Device(Fault::Fifo(_)))),
            Injection::Syndrome(_) => assert_eq!(e, Error::Device(Fault::Syndrome(7))),
            _ => {
                assert!(matches!(
                    e,
                    Error::Timeout {
                        waiting_for: Wait::Data,
                        ..
                    }
                ));
                assert!(matches!(
                    s.run(c.recover(&s)),
                    Err(Error::Timeout {
                        waiting_for: Wait::Complete,
                        ..
                    })
                ));
            }
        }
        assert_eq!(c.state(), State::Changing);
        s.with_device(|d, _| d.clear_faults());
        s.run(c.recover(&s)).unwrap();
        clean(&s, 4);
    }
    s.run(c.program(&s, binding, &key())).unwrap();
    s.with_device(|d, _| d.reset());
    master.after_reset();
    c.after_reset(&s);
    assert!(!c.live(4));
    assert_eq!(c.detected(), None);
    s.run(c.start(&mut master, &s)).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(c.program(&s, binding, &key())), Err(Error::Gone));
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut master = Master::new(hw::testing::ZeroMmio);
    let mut c = Controller::new(hw::testing::ZeroMmio, hw::testing::ZeroMmio, profile(), CFG);
    let binding = profile().binding(0, 512).unwrap();
    let wrapped = key();
    let mut out = [0; 32];
    {
        let f = c.start(&mut master, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.program(&h, binding, &wrapped);
        hw::testing::assert_send(&f);
        println!("program {}", size_of_val(&f));
    }
    {
        let f = c.derive_secret(&h, &wrapped, &mut out);
        hw::testing::assert_send(&f);
        println!("derive_secret {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn storage_host_binding_and_revocation() {
    use qcom_ice::keys::{Manager, Slots, Update};
    let s = sim();
    let m = s.mmio();
    let (mut master, mut c) = setup(&m);
    let p = profile();
    let mut slots = Slots::external();
    assert!(!c.available(&p, 15));
    s.run(c.start(&mut master, &s)).unwrap();
    assert!(c.available(&p, 15));
    assert!(!c.available(&p, 16));
    let update = Update::Install {
        slot: 15,
        data_unit: 4096,
        key: key(),
    };
    s.run(slots.update(&s, &p, &mut c, update)).unwrap();
    let req = qcom_ice::Context {
        slot: 15,
        data_unit: 4096,
        dun: 42,
    };
    slots.check_io(&p, req, 4096, u64::MAX).unwrap();
    assert!(c.live(15));
    assert!(
        slots
            .check_io(
                &p,
                qcom_ice::Context {
                    data_unit: 512,
                    ..req
                },
                4096,
                u64::MAX
            )
            .is_err()
    );
    s.run(slots.update(&s, &p, &mut c, Update::Evict(15)))
        .unwrap();
    assert!(slots.check_io(&p, req, 4096, u64::MAX).is_err());
    assert!(!c.live(15));
    clean(&s, 15);
    s.run(c.stop(&s)).unwrap();
}
