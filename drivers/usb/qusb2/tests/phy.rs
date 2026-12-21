//! Power handoff, role changes and wakeup against the device model.
mod common;

use common::{bring_up, config, world, world_with};
use hw::{
    Mmio, Reg,
    time::{ms, us},
};
use probe::{fault::FaultyHal, query};
use proptest::prelude::*;
use qusb2::{
    Config, Controller, Error, Fault, Inputs, Invalid, Line, Resource, Role, State, Trim,
    Unsupported, Wait, Write, regs as r,
};
use qusb2_model::{Fault as Inject, ModelConfig, resources};

#[test]
fn probe_rejects_bad_host_script_without_touching_hardware() {
    let (s, _) = world();
    for offset in [usize::MAX, 0x2000, 0x1a0, 1] {
        let bad = [Write::new(Reg::new(offset), 4)];
        let cfg = Config {
            host_init: Some(&bad),
            ..config()
        };
        assert!(
            matches!(Controller::new(s.mmio(),cfg),Err(Error::Invalid(Invalid::Register(x))) if x==offset)
        );
    }
    assert_eq!(s.records(), []);
}

#[test]
fn host_tuning_then_device_reloads_the_fuse_even_when_zero() {
    let (s, mut phy) = world();
    let mut p = resources(&s);
    let inputs = Inputs {
        trim: Trim::from_efuse(4, 0, 3),
        bandgap_bypass: true,
        eud_enabled: false,
    };
    s.run(phy.start(&s, &mut p, Role::Host, inputs)).unwrap();
    assert_eq!(s.mmio().read(r::PORT_TUNE1), 0xce);
    assert_eq!(s.mmio().read(r::DEBUG_CTRL1), 9);
    assert_eq!(s.mmio().read(r::BIAS_CTRL_2), 0x28);
    s.run(phy.stop(&s, &mut p)).unwrap();
    let zero = Inputs {
        trim: Trim::from_efuse(0, 0, 3),
        ..Inputs::default()
    };
    s.run(phy.start(&s, &mut p, Role::Device, zero)).unwrap();
    assert_eq!(s.mmio().read(r::PORT_TUNE1), 0x0d);
    assert_eq!(s.mmio().read(r::DEBUG_CTRL1), 0);
    assert_eq!(s.mmio().read(r::BIAS_CTRL_2), 0x31);
}

#[test]
fn external_debugger_hand_off_and_dpdm_do_not_cycle_the_rails() {
    let (s, mut phy) = world();
    let mut p = resources(&s);
    s.run(phy.keep_eud(&s, &mut p)).unwrap();
    let busy = Inputs {
        eud_enabled: true,
        ..Inputs::default()
    };
    assert_eq!(
        s.run(phy.start(&s, &mut p, Role::Host, busy)),
        Err(Error::Unsupported(Unsupported::Debugger))
    );
    assert_eq!(
        s.run(phy.enable_dpdm(&s, &mut p, busy)),
        Err(Error::Unsupported(Unsupported::Debugger))
    );
    assert_eq!(s.trace(), []);
    assert_eq!(phy.state(), State::Debugger);
    bring_up(&s, &mut phy);
    s.with_device(|m, _| assert_eq!(m.transitions().len(), 9));
    s.run(phy.stop(&s, &mut p)).unwrap();
    s.run(phy.enable_dpdm(&s, &mut p, Inputs::default()))
        .unwrap();
    let start = s.now();
    s.run(phy.drive_dp_pulse(&s, &mut p, Inputs::default()))
        .unwrap();
    assert_eq!(s.now().since(start), ms(220));
    assert_eq!(phy.state(), State::Dpdm);
    s.with_device(|m, _| {
        assert_eq!(m.votes().len(), 4);
        assert_eq!(m.pulse(), Some(ms(200)));
        assert_eq!(m.violations(), 0);
    });
    bring_up(&s, &mut phy);
    assert_eq!(
        s.run(phy.drive_dp_pulse(&s, &mut p, Inputs::default())),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(s.mmio().read(r::DEBUG_CTRL3) & 0xd1, 0);
}

#[test]
fn suspended_wake_is_level_sensitive_and_resume_only_resets_if_unlocked() {
    let (s, mut phy) = world();
    bring_up(&s, &mut phy);
    let mut p = resources(&s);
    for (line, previous) in [
        (Line::Idle, 0u8),
        (Line::FullOrHighSpeed, 1),
        (Line::LowSpeed, 2),
    ] {
        s.run(phy.suspend(&s, &mut p, line)).unwrap();
        for observed in 0..4 {
            s.with_device(|m, _| m.set_lines(observed & 1 != 0, observed & 2 != 0));
            assert_eq!(s.irq_asserted(), previous != observed);
        }
        if line == Line::LowSpeed {
            s.with_device(|m, _| m.inject(Inject::LoseLock));
        }
        s.run(phy.resume(&s, &mut p)).unwrap();
        assert!(phy.ready().unwrap());
        assert!(!s.irq_asserted());
    }
    let trace = s.trace();
    assert_eq!(
        query::writes(&trace, r::PLL_CORE_INPUT_OVERRIDE.offset)
            .map(|(_, v)| v)
            .collect::<Vec<_>>(),
        [0x70, 0x10]
    );
    assert_eq!(
        query::writes(&trace, r::TEST1.offset)
            .map(|(_, v)| v)
            .collect::<Vec<_>>(),
        [0x91, 0x90, 0x91, 0x90]
    );
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn elapsed_time_and_pll_timeout() {
    let model = ModelConfig {
        calibration: us(167),
        ..ModelConfig::default()
    };
    let (s, mut phy) = world_with(config(), model);
    let mut p = resources(&s);
    let h = FaultyHal::new(&s).early_sleeps(2);
    s.run(phy.start(&h, &mut p, Role::Device, Inputs::default()))
        .unwrap();
    assert!(s.now().as_nanos() >= 267_000);
    s.run(phy.suspend(&h, &mut p, Line::LowSpeed)).unwrap();
    s.with_device(|m, _| m.inject(Inject::PllStuck));
    let err = s.run(phy.resume(&h, &mut p)).unwrap_err();
    assert!(matches!(
        err,
        Error::Timeout {
            waiting_for: Wait::Lock,
            ..
        }
    ));
    assert_eq!(phy.state(), State::Failed);
    s.with_device(|m, _| {
        assert_eq!(m.votes(), []);
        assert_eq!(m.violations(), 0);
    });
    s.run(phy.stop(&s, &mut p)).unwrap();
    assert!(matches!(
        s.run(phy.start(&s, &mut p, Role::Device, Inputs::default())),
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    s.with_device(|m, _| m.clear_faults());
    s.run(phy.stop(&s, &mut p)).unwrap();
    bring_up(&s, &mut phy);
}

#[test]
fn all_supply_and_clock_failures_leave_an_unwindable_prefix() {
    for resource in [
        Resource::Vdd,
        Resource::Vdda18,
        Resource::Vdda33,
        Resource::Refgen,
        Resource::RefClkSrc,
        Resource::RefClk,
        Resource::CfgAhb,
        Resource::PhyReset,
    ] {
        for enable in [true, false] {
            let (s, mut phy) = world();
            let mut p = resources(&s);
            s.with_device(|m, _| m.inject(Inject::Refuse(resource, enable)));
            let err = s
                .run(async {
                    phy.start(&s, &mut p, Role::Device, Inputs::default())
                        .await?;
                    phy.stop(&s, &mut p).await
                })
                .unwrap_err();
            assert_eq!(err, Error::Device(Fault::Resource { resource, enable }));
            s.run(phy.stop(&s, &mut p)).unwrap();
            s.with_device(|m, _| {
                assert_eq!(m.violations(), 0);
                assert_eq!(m.votes(), []);
            });
            bring_up(&s, &mut phy);
        }
    }
}

#[test]
fn removed_and_state_errors_are_distinct() {
    let (s, mut phy) = world();
    assert_eq!(phy.ready(), Err(Error::Invalid(Invalid::State)));
    bring_up(&s, &mut phy);
    s.with_device(|m, _| m.vanish());
    assert_eq!(phy.ready(), Err(Error::Gone));
}

proptest! {
    #[test]
    fn efuse_mask_is_exact(raw:u32,shift in 0u8..36,width in 0u8..7,old:u8) {
        let trim=Trim::from_efuse(raw,shift,width);
        if (1..=4).contains(&width) && shift+width<=32 {
            let mut expected=old&15;
            for index in 0..width {if raw & (1<<(shift+index))!=0 {expected|=1<<(4+index);}}
            prop_assert_eq!(trim.unwrap().apply(old),expected);
        } else {prop_assert_eq!(trim,None);}
    }

    #[test]
    fn tuning_offsets_stay_in_the_writable_window(offset in 0usize..2048){
        let w=Write::new(Reg::new(offset),0);
        prop_assert_eq!(w.valid(),offset+4<=1024 && offset.trailing_zeros()>=2 && ![0x2a0,0x1a0].contains(&offset));
    }

    #[test]
    fn overrides_win_and_wake_polarity_tracks_the_line(tune:Option<u8>,bias:Option<u8>,bypass:bool,prev in 0u8..3,observed in 0u8..4) {
        let (s,mut phy)=world_with(Config{tunes:[tune,None,None,None,None],bias,..config()},ModelConfig::default());
        let mut p=resources(&s);
        s.run(phy.start(&s,&mut p,Role::Device,Inputs{bandgap_bypass:bypass,..Inputs::default()})).unwrap();
        prop_assert_eq!(s.mmio().read(r::PORT_TUNE1),u32::from(tune.unwrap_or(0xad)));
        prop_assert_eq!(s.mmio().read(r::BIAS_CTRL_2),u32::from(bias.unwrap_or(if bypass {0x28}else{0x31})));
        let line=[Line::Idle,Line::FullOrHighSpeed,Line::LowSpeed][usize::from(prev)];
        s.run(phy.suspend(&s,&mut p,line)).unwrap();
        s.with_device(|m,_|m.set_lines(observed&1!=0,observed&2!=0));
        prop_assert_eq!(s.irq_asserted(),observed!=prev);
        s.run(phy.stop(&s,&mut p)).unwrap();
        s.with_device(|m,_|assert_eq!(m.violations(),0));
    }
}

#[test]
fn a_dropped_wake_write_cannot_leave_silent_suspension() {
    use probe::fault::{DropWrites, Faulty};
    let (s, _) = world();
    let mmio = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: r::INTR_CTRL.offset,
        },
    );
    let mut phy = Controller::new(mmio, config()).unwrap();
    let mut p = resources(&s);
    s.run(phy.start(&s, &mut p, Role::Device, Inputs::default()))
        .unwrap();
    let err = s.run(phy.suspend(&s, &mut p, Line::LowSpeed)).unwrap_err();
    assert_eq!(
        err,
        Error::Device(Fault::Readback {
            offset: r::INTR_CTRL.offset,
            wanted: 0x0b,
            got: 0
        })
    );
    assert_eq!(phy.state(), State::Failed);
    s.with_device(|m, _| assert_eq!(m.votes(), []));
}
