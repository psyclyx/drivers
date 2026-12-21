//! Charger input initialization and legacy Type-C detection recovery.
use core::pin::pin;
use hw::{exec::step, time::ms};
use qcom_smb5::{
    Controller, Error, Fault, Input, Invalid, Partner, Port, Role, Rp, State, Unsupported,
    connector::Cause,
    input::{Conditioning, Floating, Setup},
    regs::{
        AICL_OPTIONS, AICL_RERUN_TIME, APSD_STATUS, CHG_ENABLE, CMD_IL, DC_LIMIT, DC_LOAD,
        DEBUG_SNK, LEGACY_CABLE, OTG, RESUME_1, RESUME_2, RT_STS, THERMREG_SRC, TYPE_C_CFG,
        TYPE_C_MISC, TYPE_C_MODE, TYPE_C_SNK, U_USB_CFG, USB_LOAD, USB_OPTIONS_2, VCONN,
    },
};
use qcom_smb5_model::{BANK, CONFIG, Page, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::{PauseAfter, TargetBus};

const INPUTS: Setup = Setup {
    floating: Floating::Dedicated,
    conditioning: Conditioning::Oplus,
    dc_ma: Some(100),
};

fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut ctrl = Controller::new(CONFIG);
    h.run(ctrl.start(&mut b, &h)).unwrap();
    b.log.clear();
    (h, b, ctrl)
}
fn page(b: &mut TargetBus, p: Peripheral) -> &mut [u8; 256] {
    &mut b.target::<Page>(p).unwrap().regs
}

#[test]
fn legacy_role_toggle_holds_disabled_only_when_needed() {
    for (status, wait) in [(0, 0), (1, 0), (2, 50)] {
        let (h, mut b, mut c) = setup();
        page(&mut b, BANK.typec)[LEGACY_CABLE as usize] = status;
        let start = h.now();
        h.run(c.typec(&mut b, &h, Role::TrySink, Rp::Default, true))
            .unwrap();
        assert_eq!(h.now(), start + ms(wait));
        assert_eq!(
            page(&mut b, BANK.typec)[TYPE_C_MODE as usize],
            Role::TrySink.bits()
        );
    }
}

#[test]
fn cable_present_reset_needs_quiescence_and_retains_remaining_time() {
    let (h, mut b, mut c) = setup();
    assert!(!h.run(c.reset_legacy(&mut b, &h)).unwrap());
    let cc = page(&mut b, BANK.typec);
    cc[LEGACY_CABLE as usize] = 2;
    cc[TYPE_C_MISC as usize] = 9;
    assert_eq!(
        h.run(c.reset_legacy(&mut b, &h)),
        Err(Error::Invalid(Invalid::Conflict))
    );
    assert!(!b.log.iter().any(|t| t.2));
    h.run(c.usb(&mut b, &h, Input::Suspend)).unwrap();
    for (p, r, bits) in [
        (BANK.charger, CHG_ENABLE, 1),
        (BANK.dcdc, OTG, 1),
        (BANK.typec, VCONN, 2),
    ] {
        page(&mut b, p)[r as usize] = bits;
        assert_eq!(
            h.run(c.reset_legacy(&mut b, &h)),
            Err(Error::Invalid(Invalid::Conflict))
        );
        page(&mut b, p)[r as usize] = 0;
    }
    page(&mut b, BANK.typec)[U_USB_CFG as usize] = 1;
    assert_eq!(
        h.run(c.reset_legacy(&mut b, &h)),
        Err(Error::Unsupported(Unsupported::Micro))
    );
    page(&mut b, BANK.typec)[U_USB_CFG as usize] = 0;
    assert!(h.run(c.reset_legacy(&mut b, &h)).unwrap());
    let start = h.now();
    assert!(c.legacy_pending());
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 1);
    page(&mut b, BANK.typec)[LEGACY_CABLE as usize] = 0;
    assert_eq!(h.run_within(ms(9), c.role(&mut b, &h, Role::Dual)), None);
    h.run(c.stop(&mut b, &h)).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    h.advance_to(start + ms(49));
    assert!(step(pin!(c.role(&mut b, &h, Role::Dual))).is_pending());
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 1);
    h.run(c.role(&mut b, &h, Role::Dual)).unwrap();
    assert_eq!(h.now(), start + ms(50));
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 0);
    assert!(!c.legacy_pending());
}

fn legacy() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let (h, mut b, c) = setup();
    page(&mut b, BANK.typec)[LEGACY_CABLE as usize] = 2;
    page(&mut b, BANK.usb)[CMD_IL as usize] = 1;
    (h, b, c)
}
#[test]
fn lost_role_write_and_readback_start_the_hold_at_confirmation() {
    let (h, mut b, mut c) = legacy();
    h.run(c.reset_legacy(&mut b, &h)).unwrap();
    let write = b
        .log
        .iter()
        .position(|t| t.0 == BANK.typec && t.1 == TYPE_C_MODE && t.2)
        .unwrap()
        + 1;
    for cut in [write, write + 1] {
        let (h, mut b, mut c) = legacy();
        let mut delayed = PauseAfter::new(&mut b, cut);
        assert!(step(pin!(c.reset_legacy(&mut delayed, &h))).is_pending());
        assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 1);
        assert!(c.legacy_pending());
        h.advance(ms(39));
        let retry = h.now();
        h.run(c.role(&mut b, &h, Role::Sink)).unwrap();
        assert_eq!(h.now(), retry + ms(50));
        assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 2);
    }
}
#[test]
fn ignored_disable_and_unsolicited_role_change_rearm_from_verified_off() {
    let (h, mut b, mut c) = legacy();
    let mismatch = Error::Device(Fault::Readback(TYPE_C_MODE));
    b.target::<Page>(BANK.typec).unwrap().stuck = Some(TYPE_C_MODE);
    assert_eq!(h.run(c.reset_legacy(&mut b, &h)), Err(mismatch));
    b.target::<Page>(BANK.typec).unwrap().stuck = None;
    let start = h.now();
    assert!(step(pin!(c.role(&mut b, &h, Role::Dual))).is_pending());
    page(&mut b, BANK.typec)[TYPE_C_MODE as usize] = 0x84;
    assert_eq!(h.run(c.role(&mut b, &h, Role::Dual)), Err(mismatch));
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 0x81);
    assert!(c.legacy_pending());
    assert_eq!(h.now(), start + ms(50));
    // A new water indication must block dual-role enable after the wait.
    page(&mut b, BANK.typec)[TYPE_C_MISC as usize] = 0x80;
    assert_eq!(
        h.run(c.role(&mut b, &h, Role::Dual)),
        Err(Error::Device(Fault::Water))
    );
    assert_eq!(h.now(), start + ms(100));
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 0x81);
}
#[test]
fn protection_withdraws_output_before_waiting_for_rd() {
    let (h, mut b, mut c) = legacy();
    h.run(c.reset_legacy(&mut b, &h)).unwrap();
    let start = h.now();
    page(&mut b, BANK.dcdc)[OTG as usize] = 1;
    page(&mut b, BANK.typec)[VCONN as usize] = 3;
    assert!(step(pin!(c.protect(&mut b, &h, Cause::Water))).is_pending());
    assert_eq!(page(&mut b, BANK.dcdc)[OTG as usize], 0);
    assert_eq!(page(&mut b, BANK.typec)[VCONN as usize], 1);
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 1);
    h.advance(ms(20));
    h.run(c.protect(&mut b, &h, Cause::Water)).unwrap();
    assert_eq!(h.now(), start + ms(50));
    assert_eq!(page(&mut b, BANK.typec)[TYPE_C_MODE as usize], 2);
}

fn detached() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let (h, mut b, c) = setup();
    page(&mut b, BANK.usb)[RT_STS as usize] = 0;
    page(&mut b, BANK.typec)[TYPE_C_MODE as usize] = Role::Disabled.bits();
    for (p, r) in [
        (BANK.charger, RESUME_1),
        (BANK.charger, RESUME_2),
        (BANK.usb, USB_OPTIONS_2),
        (BANK.usb, AICL_OPTIONS),
        (BANK.usb, USB_LOAD),
        (BANK.usb, TYPE_C_CFG),
        (BANK.typec, DEBUG_SNK),
        (BANK.dc, DC_LOAD),
        (BANK.misc, THERMREG_SRC),
    ] {
        page(&mut b, p)[r as usize] = 255;
    }
    (h, b, c)
}
#[test]
fn detached_setup_updates_only_selected_fields_and_leaves_thermal_intact() {
    for policy in [
        Floating::Dedicated,
        Floating::Standard,
        Floating::Suspend,
        Floating::DisableCharging,
    ] {
        for keep in [0, 4, 0x40, 0x44] {
            let (h, mut b, mut c) = detached();
            page(&mut b, BANK.usb)[AICL_OPTIONS as usize] = 0xbb | keep;
            h.run(c.input_setup(
                &mut b,
                &h,
                Setup {
                    floating: policy,
                    ..INPUTS
                },
            ))
            .unwrap();
            assert!(h.run(c.gate(&mut b, &h)).unwrap().inhibited());
            assert_eq!(c.state(), State::Running);
            assert_eq!(c.profile(), None);
            let usb = page(&mut b, BANK.usb);
            assert_eq!(usb[AICL_OPTIONS as usize], 0x13 | keep);
            assert_eq!(usb[USB_OPTIONS_2 as usize], 0xd8 | policy as u8);
            assert_eq!(usb[USB_LOAD as usize], 0xf3);
            assert_eq!(usb[TYPE_C_CFG as usize], 0x7f);
            assert_eq!(page(&mut b, BANK.misc)[AICL_RERUN_TIME as usize], 1);
            assert_eq!(page(&mut b, BANK.misc)[THERMREG_SRC as usize], 255);
            assert_eq!(page(&mut b, BANK.typec)[DEBUG_SNK as usize], 0xe7);
            assert_eq!(page(&mut b, BANK.charger)[RESUME_1 as usize], 0xfd);
            assert_eq!(page(&mut b, BANK.charger)[RESUME_2 as usize], 0xbf);
            assert_eq!(page(&mut b, BANK.dcdc)[DC_LIMIT as usize], 2);
            assert_eq!(page(&mut b, BANK.dc)[DC_LOAD as usize], 0xdf);
            assert!(
                !b.log
                    .iter()
                    .any(|t| t.2 && t.0 == BANK.misc && t.1 == THERMREG_SRC)
            );
        }
    }
}
#[test]
fn float_only_preserves_a_running_dc_input_and_custom_timing() {
    let (h, mut b, mut c) = detached();
    page(&mut b, BANK.dc)[RT_STS as usize] = 16;
    let setup = Setup {
        floating: Floating::DisableCharging,
        conditioning: Conditioning::Preserve,
        dc_ma: None,
    };
    h.run(c.input_setup(&mut b, &h, setup)).unwrap();
    assert_eq!(page(&mut b, BANK.usb)[USB_OPTIONS_2 as usize], 0xdc);
    assert_eq!(page(&mut b, BANK.typec)[DEBUG_SNK as usize], 255);
    assert_eq!(page(&mut b, BANK.usb)[AICL_OPTIONS as usize], 255);
    assert!(
        !b.log
            .iter()
            .any(|t| t.0 == BANK.dc || t.0 == BANK.dcdc && t.1 == DC_LIMIT)
    );
}
#[test]
fn setup_rejects_active_paths_and_bad_caps_before_writes() {
    for (p, r, bits) in [
        (BANK.typec, TYPE_C_MODE, 2),
        (BANK.typec, TYPE_C_MISC, 1),
        (BANK.typec, VCONN, 2),
        (BANK.usb, RT_STS, 16),
        (BANK.dc, RT_STS, 16),
        (BANK.dcdc, OTG, 1),
        (BANK.charger, CHG_ENABLE, 1),
    ] {
        let (h, mut b, mut c) = detached();
        page(&mut b, p)[r as usize] = bits;
        assert_eq!(
            h.run(c.input_setup(&mut b, &h, INPUTS)),
            Err(Error::Invalid(Invalid::Conflict))
        );
        assert!(!b.log.iter().any(|t| t.2));
    }
    let (h, mut b, mut c) = detached();
    for ma in [0, 101, CONFIG.cap.dc_ma + 50] {
        assert!(
            h.run(c.input_setup(
                &mut b,
                &h,
                Setup {
                    dc_ma: Some(ma),
                    ..INPUTS
                }
            ))
            .is_err()
        );
        assert_eq!(b.log.len(), 0);
    }
}
#[test]
fn cancellation_and_stuck_programming_cannot_authorize_an_input() {
    let (h, mut b, mut c) = detached();
    h.run(c.input_setup(&mut b, &h, INPUTS)).unwrap();
    let count = b.log.len();
    for cut in 1..=count {
        let (h, mut b, mut c) = detached();
        let mut delayed = PauseAfter::new(&mut b, cut);
        assert!(step(pin!(c.input_setup(&mut delayed, &h, INPUTS))).is_pending());
        if b.log.iter().any(|t| t.2) {
            assert_eq!(c.state(), State::Configuring);
            assert_eq!(
                h.run(c.usb(&mut b, &h, Input::Current(500))),
                Err(Error::Invalid(Invalid::State))
            );
        }
        h.run(c.stop(&mut b, &h)).unwrap();
        h.run(c.start(&mut b, &h)).unwrap();
        h.run(c.input_setup(&mut b, &h, INPUTS)).unwrap();
        assert_eq!(page(&mut b, BANK.usb)[USB_OPTIONS_2 as usize], 0xd8);
    }
    println!("{count} startup transfers");
    for (p, r) in [
        (BANK.usb, AICL_OPTIONS),
        (BANK.dc, DC_LOAD),
        (BANK.charger, RESUME_2),
        (BANK.usb, USB_OPTIONS_2),
    ] {
        let (h, mut b, mut c) = detached();
        b.target::<Page>(p).unwrap().stuck = Some(r);
        assert_eq!(
            h.run(c.input_setup(&mut b, &h, INPUTS)),
            Err(Error::Device(Fault::Readback(r)))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.profile(), None);
    }
}
#[test]
fn floating_sdp_requires_suspension_and_respects_inhibits() {
    let (h, mut b, mut c) = setup();
    let usb = page(&mut b, BANK.usb);
    usb[APSD_STATUS as usize] = 1;
    usb[APSD_STATUS as usize + 1] = 16;
    let denied = Err(Error::Invalid(Invalid::Conflict));
    assert_eq!(h.run(c.floating_sdp(&mut b, &h)), denied);
    h.run(c.usb(&mut b, &h, Input::Suspend)).unwrap();
    for flags in [2, 4, 6] {
        page(&mut b, BANK.usb)[USB_OPTIONS_2 as usize] = flags;
        assert_eq!(h.run(c.floating_sdp(&mut b, &h)), denied);
        assert_eq!(page(&mut b, BANK.usb)[USB_OPTIONS_2 as usize], flags);
    }
    page(&mut b, BANK.usb)[USB_OPTIONS_2 as usize] = 0x88;
    page(&mut b, BANK.usb)[APSD_STATUS as usize + 1] = 8;
    assert_eq!(
        h.run(c.floating_sdp(&mut b, &h)),
        Err(Error::Invalid(Invalid::Port))
    );
    page(&mut b, BANK.usb)[APSD_STATUS as usize + 1] = 16;
    h.run(c.floating_sdp(&mut b, &h)).unwrap();
    assert_eq!(page(&mut b, BANK.usb)[USB_OPTIONS_2 as usize], 0x89);
    assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
}
#[test]
fn sink_accessory_is_one_hot_and_preserves_normal_port_classification() {
    for code in 0..=255 {
        let expected = match code & 0x7f {
            0x40 => Some(Rp::Default),
            0x20 => Some(Rp::A1_5),
            0x10 => Some(Rp::A3),
            _ => None,
        };
        assert_eq!(Port::accessory_rp(code), expected);
    }
    for (code, level) in [(64, Rp::Default), (32, Rp::A1_5), (16, Rp::A3)] {
        let (h, mut b, mut c) = setup();
        let cc = page(&mut b, BANK.typec);
        cc[TYPE_C_MISC as usize] = 9;
        cc[TYPE_C_SNK as usize] = code;
        assert_eq!(
            h.run(c.accessory(&mut b, &h)),
            Err(Error::Invalid(Invalid::Port))
        );
        page(&mut b, BANK.typec)[DEBUG_SNK as usize] = 0xe7;
        assert_eq!(h.run(c.accessory(&mut b, &h)), Ok(level));
        assert_eq!(page(&mut b, BANK.typec)[DEBUG_SNK as usize], 0xf7);
        assert_eq!(h.run(c.port(&mut b, &h)).unwrap().partner, Partner::Debug);
        b.target::<Page>(BANK.typec).unwrap().unplug = Some(0);
        assert_eq!(
            h.run(c.accessory(&mut b, &h)),
            Err(Error::Device(Fault::Unstable))
        );
    }
}

#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let h = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    macro_rules! measure {
        ($future:expr) => {{
            let f = $future;
            hw::testing::assert_send(&f);
            println!("{} {}", stringify!($future), size_of_val(&f));
        }};
    }
    measure!(c.reset_legacy(&mut b, &h));
    measure!(c.typec(&mut b, &h, Role::Sink, Rp::Default, true));
    measure!(c.input_setup(&mut b, &h, INPUTS));
    measure!(c.floating_sdp(&mut b, &h));
    measure!(c.accessory(&mut b, &h));
}
