//! Timing, interrupt, fault handling and host capability selection.
mod common;

use common::*;
use hw::{Mmio, time::us};
use qcom_ice::{
    Config, Context, Engine, Error, Fault, Invalid, Irq, Profile, State, Unsupported, Version,
    Wait, regs,
};
use qcom_ice_model::{Fault as Inject, HOST, ModelConfig};

#[test]
fn start_preserves_options_waits_and_acknowledges_only_enabled_errors() {
    let (s, mut e) = bring_up();
    assert_eq!(
        e.version(),
        Some(Version {
            major: 3,
            minor: 1,
            step: 2
        })
    );
    assert_eq!(e.state(), State::Ready);
    assert!(s.now().since(hw::Instant::ZERO) >= us(120));
    let irq = e.irq_handle();
    s.with_device(|m, _| {
        assert_eq!(m.advanced(), 0x0d80_7180);
        assert_eq!(m.mask(), !0xdfbf);
        m.inject(Inject::Irq(0xffff));
    });
    assert!(s.irq_asserted());
    assert_eq!(irq.take_irq(), Ok(Irq(0xdfbf)));
    assert_eq!(s.with_device(|m, _| m.status()), 0x2040);
    assert!(!s.irq_asserted());
    assert_eq!(irq.take_irq(), Ok(Irq(0)));
    e.stop(&s).unwrap();
    assert_eq!(e.state(), State::Stopped);
    assert_eq!(s.with_device(|m, _| m.mask()), u32::MAX);
    s.with_device(|m, _| m.reset());
    s.run(e.start(&s)).unwrap();
    assert_eq!(e.state(), State::Ready);
    s.with_device(|m, _| m.vanish());
    assert_eq!(irq.take_irq(), Err(Error::Gone));
    assert_eq!(e.stop(&s), Err(Error::Gone));
}

#[test]
fn caller_without_a_stream_irq_keeps_errors_masked() {
    let (s, _) = world_with(ModelConfig {
        mask: 0,
        ..ModelConfig::default()
    });
    let mut e = Engine::new(
        s.mmio(),
        Config {
            interrupts: false,
            ..Config::LINUX
        },
    );
    s.run(e.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Inject::Irq(1)));
    assert_eq!(e.irq_handle().take_irq(), Ok(Irq(0)));
    assert!(!s.irq_asserted());
    assert_eq!(s.with_device(|m, _| m.status()), 1);
}

#[test]
fn revision_and_fuse_policy() {
    for (version, fuses, want) in [
        (
            0x0201_0000,
            0,
            Err(Error::Unsupported(Unsupported::Version(0x0201_0000))),
        ),
        (
            0x0300_0000,
            1,
            Err(Error::Unsupported(Unsupported::Fuses(1))),
        ),
        (
            0x0301_ffff,
            4,
            Err(Error::Unsupported(Unsupported::Fuses(4))),
        ),
        (0x0302_0000, u32::MAX, Ok(())),
        (
            0x0400_0000,
            2,
            Err(Error::Unsupported(Unsupported::Fuses(2))),
        ),
    ] {
        let (s, mut e) = world_with(ModelConfig {
            version,
            fuses,
            ..ModelConfig::default()
        });
        assert_eq!(s.run(e.start(&s)), want);
    }
}

#[test]
fn startup_faults_fail_closed_and_recover_after_reset() {
    for (fault, want) in [
        (
            Inject::Stuck,
            Error::Timeout {
                waiting_for: Wait::Bist,
                timeout: hw::Timeout {
                    after: fast().bist.limit,
                    last: Some(0xa000_0000),
                },
            },
        ),
        (Inject::Bist(5), Error::Device(Fault::SelfTest(5))),
        (
            Inject::DropAdvanced,
            Error::Device(Fault::Write(regs::ICE_REGS_ADVANCED_CONTROL.offset)),
        ),
    ] {
        let (s, mut e) = world();
        s.with_device(|m, _| m.inject(fault));
        assert_eq!(s.run(e.start(&s)), Err(want));
        assert_eq!(e.state(), State::Failed);
        s.with_device(|m, _| {
            assert_eq!(m.mask(), u32::MAX);
            m.clear_faults();
            m.reset();
        });
        s.run(e.start(&s)).unwrap();
        assert_eq!(e.state(), State::Ready);
    }
}

#[test]
fn first_matching_capability_and_slot_limits() {
    let (s, _) = world_with(ModelConfig {
        capabilities: vec![0x0004_ff00, 0x0003_ff01, 0x0003_0900, 0x0003_8100],
        ..ModelConfig::default()
    });
    let p = Profile::discover(&s.mmio().window(HOST)).unwrap();
    assert_eq!(p.slots(), 16);
    assert_eq!(p.table_offset(), 0x800);
    assert_eq!(p.binding(15, 512).unwrap().capability, 2);
    assert_eq!(p.binding(1, 65536).unwrap().capability, 3);
    assert_eq!(p.binding(3, 4096).unwrap().size_mask, 8);
    assert_eq!(
        p.binding(3, 1024),
        Err(Error::Invalid(Invalid::DataUnit(1024)))
    );
    assert_eq!(p.binding(16, 4096), Err(Error::Invalid(Invalid::Slot(16))));
    let ctx = Context {
        slot: 1,
        data_unit: 4096,
        dun: u64::MAX,
    };
    assert!(p.check_io(ctx, 4096, u64::MAX).is_ok());
    assert_eq!(
        p.check_io(ctx, 8192, u64::MAX),
        Err(Error::Invalid(Invalid::Dun))
    );
    assert_eq!(
        p.check_io(ctx, 4096, u64::from(u32::MAX)),
        Err(Error::Invalid(Invalid::Dun))
    );
    assert_eq!(
        p.check_io(ctx, 0, u64::MAX),
        Err(Error::Invalid(Invalid::Length(0)))
    );
    assert_eq!(
        p.check_io(ctx, 4097, u64::MAX),
        Err(Error::Invalid(Invalid::Length(4097)))
    );
}

#[test]
fn empty_or_unusable_capability_array() {
    for capabilities in [vec![], vec![0x30101, 0x40900, 0x30000]] {
        let (s, _) = world_with(ModelConfig {
            capabilities,
            ..ModelConfig::default()
        });
        assert_eq!(
            Profile::discover(&s.mmio().window(HOST)),
            Err(Error::Unsupported(Unsupported::Algorithm))
        );
    }
}

#[test]
fn stop_after_restricted_access_leaves_the_engine_untouched() {
    let (s, mut e) = world_with(ModelConfig {
        fuses: 4,
        mask: 0,
        ..ModelConfig::default()
    });
    assert!(matches!(
        s.run(e.start(&s)),
        Err(Error::Unsupported(Unsupported::Fuses(4)))
    ));
    e.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.mask(), 0);
        assert_eq!(m.advanced(), m.config().advanced);
    });
}
