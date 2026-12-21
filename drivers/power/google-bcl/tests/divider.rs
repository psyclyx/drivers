//! Divider aliases, PMU power state, restoration and failed writes.
use google_bcl::{
    Cluster, Controller, Domain, Error, Fault, Invalid, Profile, Ratios, State,
    regs::{
        AUR_STATE, BIG_DISPATCH, BIG_STATE, FILTER, GRAPHICS_STATE, HEAVY, LIGHT, MID_STATE, STEP,
        TPU_STATE,
    },
};
use google_bcl_model::{Injection, Model, ModelConfig, PROFILE};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
use syscon::{Direct, Syscon};
#[test]
fn banks() {
    let mut pmu = Direct::new(hw::ArrayMmio::<4096>::new(), 0x4000);
    for (domain, reg, on) in [
        (Domain::Middle, MID_STATE, 0x10),
        (Domain::Big, BIG_STATE, 0x10),
        (Domain::Tpu, TPU_STATE, 0),
        (Domain::Graphics, GRAPHICS_STATE, 0),
        (Domain::Aurora, AUR_STATE, 0),
    ] {
        let off = if on == 0 { 0x80 } else { 0 };
        let config = ModelConfig {
            domain,
            powered: false,
            step: 19,
        };
        let s = Sim::new(Model::new(config), DMA_BASE);
        pmu.write(reg, off).unwrap();
        let mut profile = PROFILE;
        if domain == Domain::Aurora {
            profile.ratios = Ratios::Keep;
        }
        let mut c = Controller::new(s.mmio(), domain, profile).unwrap();
        assert!(!c.start(&pmu, &s).unwrap());
        assert_eq!(c.state(), State::Suspended);
        assert_eq!(c.status(&pmu, &s).unwrap(), None);
        profile.step = 10;
        assert!(!c.configure(&pmu, &s, profile).unwrap());
        s.with_device(|d, _| {
            d.inject(Injection::Power(true));
            d.inject(Injection::Status(20));
        });
        pmu.write(reg, on).unwrap();
        assert!(c.resume(&pmu, &s).unwrap());
        assert_eq!(c.status(&pmu, &s).unwrap(), Some(20));
        s.with_device(|d, _| {
            assert_eq!(d.peek(STEP), 10);
            if domain != Domain::Aurora {
                assert_eq!((d.peek(LIGHT), d.peek(HEAVY), d.peek(FILTER)), (3, 7, 0x93));
            }
            d.inject(Injection::Power(false));
        });
        pmu.write(reg, off).unwrap();
        assert_eq!(c.status(&pmu, &s).unwrap(), None);
        s.with_device(|d, _| d.inject(Injection::Power(true)));
        pmu.write(reg, on).unwrap();
        assert!(c.resume(&pmu, &s).unwrap());
        assert_eq!(s.with_device(|d, _| d.peek(STEP)), 10);
        pmu.write(reg, off).unwrap();
        assert!(!c.stop(&pmu, &s).unwrap());
        assert_eq!(c.state(), State::Restoring);
        pmu.write(reg, on).unwrap();
        assert!(c.resume(&pmu, &s).unwrap());
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(s.with_device(|d, _| d.peek(STEP)), 19);
    }
}
#[test]
fn alias() {
    let s = Sim::new(
        Model::new(ModelConfig {
            domain: Domain::Little,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    assert!(matches!(
        Controller::new(s.mmio(), Domain::Little, PROFILE),
        Err(Error::Invalid(Invalid::Profile))
    ));
    let mut p = Profile {
        ratios: Ratios::Single(u32::MAX),
        ..PROFILE
    };
    let mut c = Controller::new(s.mmio(), Domain::Little, p).unwrap();
    c.start(&(), &s).unwrap();
    assert_eq!(s.with_device(|d, _| d.peek(FILTER)), u32::MAX);
    p.ratios = Ratios::Keep;
    c.configure(&(), &s, p).unwrap();
    assert_eq!(s.with_device(|d, _| d.peek(FILTER)), 0);
    c.stop(&(), &s).unwrap();
}
#[test]
fn rejected_write() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut pmu = Direct::new(hw::ArrayMmio::<4096>::new(), 0x4000);
    let mut c = Controller::new(s.mmio(), Domain::Tpu, PROFILE).unwrap();
    s.with_device(|d, _| d.inject(Injection::Drop(LIGHT.offset)));
    assert_eq!(
        c.start(&pmu, &s),
        Err(Error::Device(Fault::Latch(LIGHT.offset)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(s.with_device(|d, _| d.peek(HEAVY)), 7);
    c.resume(&pmu, &s).unwrap();
    s.with_device(|d, _| d.inject(Injection::Drop(STEP.offset)));
    assert!(c.stop(&pmu, &s).is_err());
    c.resume(&pmu, &s).unwrap();
    assert_eq!(s.with_device(|d, _| (d.peek(HEAVY), d.peek(STEP))), (0, 1));
    pmu.write(TPU_STATE, u32::MAX).unwrap();
    assert_eq!(c.start(&pmu, &s), Err(Error::Gone));
}
proptest! {
    #[test]
    fn dispatch(old in any::<u32>(),mask in any::<u32>(),bits in any::<u32>()){
        let mut s=Direct::new(hw::ArrayMmio::<2048>::new(),0x2000);
        s.write(BIG_DISPATCH,old).unwrap();
        Cluster::Big.update(&mut s,mask,bits).unwrap();
        prop_assert_eq!(Cluster::Big.read(&s).unwrap(),(old&!mask)|(bits&mask));
        prop_assert_eq!(Cluster::Middle.read(&s).unwrap(),0);
    }
}

#[test]
fn dispatch_readback() {
    use google_bcl::regs::{MID_DISPATCH, SYSREG};
    use probe::{Faulty, audit, fault::DropWrites};
    let sim = Sim::new(sim::FlatRegs::new(0x2000), DMA_BASE);
    for (target, reg) in [
        (Cluster::Middle, MID_DISPATCH),
        (Cluster::Big, BIG_DISPATCH),
    ] {
        let mut sys = Direct::new(
            Faulty::new(sim.mmio(), DropWrites { offset: reg.offset }),
            0x2000,
        );
        target.update(&mut sys, 0, 0xff).unwrap();
        assert_eq!(
            target.update(&mut sys, 0x33, 0x22),
            Err(Error::Device(Fault::Latch(reg.offset)))
        );
        let mut direct = Direct::new(sim.mmio(), 0x2000);
        target.update(&mut direct, u32::MAX, u32::MAX).unwrap();
        target.update(&mut direct, 0x33, 0x22).unwrap();
        assert_eq!(target.read(&direct).unwrap(), !0x11);
    }
    let trace = sim.records();
    assert_eq!(audit::fences(&trace, SYSREG).count(), 0);
    assert_eq!(audit::sync(&trace, SYSREG).count(), 0);
}
