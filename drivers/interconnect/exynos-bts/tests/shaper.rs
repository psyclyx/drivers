//! Six active register layouts, scenario arbitration and collapsed domains.
use exynos_bts::{
    Config, Controller, Error, Fault, Invalid, Ip, Latency, Limits, Pair, Scenarios, Sci, State,
    regs::{
        QMAX_THRESHOLD_R, QMAX_THRESHOLD_W, RCON, SCI_CTRL, SMC_SCHEDCTL_BUNDLE_CTRL4, TH_HIGH_R_0,
        TH_IMM_W_0,
    },
};
use exynos_bts_model::{
    Bank, CORE, Decision, Injection, Model, ModelConfig, PROFILE, Pressure, Transfer,
};
use hw::mmio::Window;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn world(bank: Bank) -> Sim<Model> {
    Sim::new(Model::new(ModelConfig::new(bank)), DMA_BASE)
}

#[test]
fn priority() {
    assert!(Scenarios::<0>::new().is_err());
    let mut t = Scenarios::<5>::new().unwrap();
    assert!(!t.release(0).unwrap());
    for (n, changed) in [(1, true), (4, true), (1, false), (3, false), (4, false)] {
        assert_eq!(t.add(n).unwrap(), changed);
    }
    assert_eq!(t.references(4), Some(2));
    for (n, expected) in [(4, 4), (4, 3), (3, 1), (1, 1), (1, 0)] {
        t.release(n).unwrap();
        assert_eq!(t.top(), expected);
    }
    assert_eq!(t.release(1), Err(Error::Invalid(Invalid::Scenario)));
    assert!(t.add(9).is_err());
    assert_eq!(t.top(), 0);
}
#[test]
fn channels() {
    let s = world(Bank::Ip);
    let mut c = Controller::new(s.mmio(), Config::Ip(&[Some(PROFILE)]));
    c.start(&s).unwrap();
    let req = Transfer {
        write: false,
        priority: 6,
        elapsed: 719,
        external: false,
        pressure: Pressure::Busy,
    };
    s.with_device(|m, _| {
        for vc in 0..4 {
            let d = Decision {
                priority: 10,
                urgent: false,
                limit: 4,
            };
            assert_eq!(m.classify(vc, req), Some(d));
            assert_eq!(
                m.classify(
                    vc,
                    Transfer {
                        elapsed: 720,
                        ..req
                    }
                ),
                Some(Decision { urgent: true, ..d })
            );
            assert_eq!(
                m.classify(
                    vc,
                    Transfer {
                        external: true,
                        write: true,
                        ..req
                    }
                ),
                Some(Decision {
                    priority: 7,
                    urgent: true,
                    limit: 42
                })
            );
            for (pressure, limit) in [
                (Pressure::Full, 2),
                (Pressure::Max0, 8),
                (Pressure::Max1, 16),
                (Pressure::Normal, 80),
            ] {
                assert_eq!(
                    m.classify(vc, Transfer { pressure, ..req }).unwrap().limit,
                    limit
                );
            }
        }
    });
    c.select(
        &s,
        0,
        Latency {
            bus1_mhz: 800,
            ns: 200,
        },
    )
    .unwrap();
    assert_eq!(c.ip().unwrap().urgent.threshold.read, 10);
}
#[test]
fn replay() {
    let s = world(Bank::Ip);
    let profiles = [
        Some(PROFILE),
        None,
        Some(Ip {
            qos: None,
            ..Ip::LINUX
        }),
    ];
    let mut c = Controller::new(s.mmio(), Config::Ip(&profiles));
    c.start(&s).unwrap();
    c.suspend(&s);
    s.with_device(|m, _| m.inject(Injection::Power(false)));
    let len = s.records().len();
    c.select(&s, 2, Latency::NONE).unwrap();
    assert!(c.ip().is_err());
    assert!(c.select(&s, 3, Latency::NONE).is_err());
    assert_eq!(s.records().len(), len);
    assert_eq!(c.start(&s), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Injection::Power(true)));
    c.start(&s).unwrap();
    assert_eq!(c.ip().unwrap(), profiles[2].unwrap());
    s.with_device(|m, _| m.inject(Injection::Lock(Some(RCON.offset))));
    assert_eq!(
        c.select(&s, 1, Latency::NONE),
        Err(Error::Device(Fault::Latch(RCON.offset)))
    );
    assert_eq!(c.scenario(), 1);
    s.with_device(|m, _| m.inject(Injection::Lock(None)));
    c.start(&s).unwrap();
    assert_eq!(c.ip().unwrap(), PROFILE);
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.ip(), Err(Error::Gone));
}
#[test]
fn early_boot_blocks() {
    for (bank, cfg) in [
        (Bank::Smc, Config::SMC),
        (Bank::Trex, Config::Trex),
        (Bank::Busc, Config::BUSC),
    ] {
        let s = Sim::new(
            Model::new(ModelConfig {
                bank,
                reset: 0x8000_8000,
            }),
            DMA_BASE,
        );
        let mut c = Controller::new(s.mmio(), cfg);
        c.start(&s).unwrap();
        s.with_device(|m, _| {
            assert!(m.writes.iter().all(|(o, _)| *o + 4 <= cfg.span()));
            match bank {
                Bank::Trex => {
                    assert_eq!(m.peek(SCI_CTRL), 0x8b07_8000);
                    assert_eq!(m.peek(TH_HIGH_R_0), 0x0808_0808);
                    assert_eq!(m.peek(TH_IMM_W_0), 0x1010_1010);
                }
                Bank::Smc => assert_eq!(m.peek(SMC_SCHEDCTL_BUNDLE_CTRL4), 0x8404_8000),
                Bank::Busc => {
                    assert_eq!(m.peek(QMAX_THRESHOLD_R), 0x8000_0060);
                    assert_eq!(m.peek(QMAX_THRESHOLD_W), 0x8000_0030);
                }
                _ => unreachable!(),
            }
        });
    }
}
#[test]
fn channels_internal() {
    let s = world(Bank::Internal);
    let mut c = Controller::new(s.mmio(), Config::Internal);
    c.start(&s).unwrap();
    c.set_vc(&s, 0x3020_1000).unwrap();
    c.suspend(&s);
    s.with_device(|m, _| {
        m.inject(Injection::Power(false));
        m.inject(Injection::Power(true));
    });
    c.start(&s).unwrap();
    assert_eq!(c.vc(), Ok(0x3020_1000));
    assert!(c.set_vc(&s, u32::MAX).is_err());
}
#[test]
fn sci() {
    let s = world(Bank::Sci);
    let profile = Sci {
        qos: Some(Pair { read: 8, write: 1 }),
        outstanding: Pair { read: 0, write: 42 },
    };
    let off = Sci {
        qos: Some(Pair::both(0)),
        outstanding: Pair::both(16),
    };
    let profiles = [Some(profile), Some(off)];
    let mut c = Controller::new(Window::new(s.mmio(), 0), Config::Sci(&profiles));
    assert!(c.start(&s).is_err());
    let mut c = c.with_core(Window::new(s.mmio(), CORE)).unwrap();
    c.start(&s).unwrap();
    assert_eq!(
        c.sci().unwrap(),
        Sci {
            qos: Some(Pair { read: 3, write: 1 }),
            outstanding: Pair {
                read: 255,
                write: 42
            }
        }
    );
    c.select(&s, 1, Latency::NONE).unwrap();
    assert_eq!(c.sci(), Ok(off));
    s.with_device(|m, _| assert!(m.writes.contains(&(CORE, 13))));
}
proptest! {
    #[test]
    fn ip_fields(qos:Option<u8>,mo:u16,busy:u16,max:[u16;2],timeout:u8,ns:u32,mhz in 1u32..1250){
        let s=world(Bank::Ip);
        let mut ip=Ip{qos:qos.map(Pair::both),outstanding:Pair::both(mo),blocking:Some(Pair::both(Limits{busy,max,..Limits::OPEN})),..PROFILE};
        ip.urgent.threshold.read=timeout;
        let rows=[Some(ip)];
        let mut c=Controller::new(s.mmio(),Config::Ip(&rows));
        let latency=Latency{bus1_mhz:mhz,ns};
        c.select(&s,0,latency).unwrap();
        c.start(&s).unwrap();
        let observed=c.ip().unwrap();
        prop_assert_eq!(observed,ip.effective(latency));
        let cycles=u64::from(ns)*u64::from(mhz)/16_000;
        let bound=if cycles==0{timeout}else{cycles.min(u64::from(timeout)) as u8};
        prop_assert_eq!(observed.urgent.threshold.read,bound);
        prop_assert_eq!(observed.outstanding.read,if mo==0{65535}else{mo});
        prop_assert_eq!(observed.qos.map(|p|p.write),qos.map(|q|q.min(15)));
        prop_assert_eq!(observed.blocking.unwrap().read.max,max);
    }
    #[test]
    fn arbitration(ops in proptest::collection::vec((0usize..8,any::<bool>()),1..100)){
        let mut refs=vec![0];
        let mut t=Scenarios::<8>::new().unwrap();
        for (i,insert) in ops{
            if insert{t.add(i).unwrap();refs.push(i);}
            else if let Some(k)=refs[1..].iter().position(|r|*r==i){t.release(i).unwrap();refs.remove(k+1);}
            else if i!=0{prop_assert!(t.release(i).is_err());}
            prop_assert_eq!(t.top(),*refs.iter().max().unwrap());
        }
    }
}
