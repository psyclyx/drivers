//! SMB5 handoff, charging, detection, error and monitor coverage.
use hw::time::ms;
use proptest::prelude::*;
use qcom_smb5::{
    Adapter, Aicl, Allowance, Charger, Chip, Controller, Error, Fault, Input, Invalid, Orientation,
    Pages, Partner, Phase, Port, Recharge, Role, Rp, Standard, State, Termination, Unsupported,
    Wait, Watchdog, wire,
};
use qcom_smb5_model::{BANK, CONFIG, PROFILE, Page, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::TargetBus;

fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    let state = s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(
        (state.current_ma, state.float_mv, state.usb_ma),
        (500, 4000, 500)
    );
    assert!(!state.charging && !state.paused && !state.boost);
    assert!(!b.log.iter().any(|t| t.2));
    (s, b, c)
}
fn page(b: &mut TargetBus, p: Peripheral) -> &mut Page {
    b.target(p).unwrap()
}
#[test]
fn program() {
    let (s, mut b, mut c) = setup();
    assert_eq!(
        s.run(c.enable(&mut b, &s, true)),
        Err(Error::Invalid(Invalid::Profile))
    );
    s.run(c.configure(&mut b, &s, PROFILE)).unwrap();
    let regs = &page(&mut b, BANK.charger).regs;
    assert_eq!(
        (regs[0x42], regs[0x61], regs[0x70], regs[0xa2]),
        (0, 30, 50, 1)
    );
    assert_eq!(&regs[0x67..0x6b], &[1, 0xeb, 0xfe, 0xb9]);
    assert_eq!(u16::from_be_bytes([regs[0x7e], regs[0x7f]]), 20037);
    assert_eq!(regs[0x51] & 7, 5);
    s.run(c.compensation(&mut b, &s, 250, 125)).unwrap();
    let regs = &page(&mut b, BANK.charger).regs;
    assert_eq!((regs[0x90], regs[0x92], regs[0x93]), (0x13, 10, 5));
    s.run(c.enable(&mut b, &s, true)).unwrap();
    assert_eq!(s.run(c.status(&mut b, &s)).unwrap().phase, Phase::Fast);
    s.run(c.pause(&mut b, &s, true)).unwrap();
    assert_eq!(s.run(c.status(&mut b, &s)).unwrap().phase, Phase::Paused);
    s.run(c.pause(&mut b, &s, false)).unwrap();
    let events = s.run(c.events(&mut b, &s)).unwrap();
    assert!(events.usb_present() && !events.absent());
    assert_eq!(events.charger, 2);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(page(&mut b, BANK.charger).regs[0x42], 0);
}
#[test]
fn recharge() {
    let (s, mut b, _) = setup();
    let mut c = Controller::new(qcom_smb5::Config {
        chip: Chip::Pm8150b,
        ..CONFIG
    });
    s.run(c.start(&mut b, &s)).unwrap();
    let p = qcom_smb5::Charge {
        recharge: Recharge::Percent(95),
        inhibit_mv: None,
        ..PROFILE
    };
    s.run(c.configure(&mut b, &s, p)).unwrap();
    let regs = &page(&mut b, BANK.charger).regs;
    assert_eq!(
        (regs[0x51] & 7, regs[0x6b], regs[0x6c], regs[0x7d]),
        (6, 0, 1, 242)
    );
    let timing = Watchdog {
        snarl_us: 1_000_000,
        bark_s: 32,
    };
    s.run(c.watchdog(&mut b, &s, timing)).unwrap();
    s.run(c.pet(&mut b, &s)).unwrap();
    let misc = page(&mut b, BANK.misc);
    assert_eq!(
        (misc.regs[0x51], misc.regs[0x53], misc.pets),
        (0x42, 0xc7, 1)
    );
}
#[test]
fn invalid_before_writes() {
    let (s, mut b, mut c) = setup();
    b.log.clear();
    for p in [
        qcom_smb5::Charge {
            float_mv: 4199,
            ..PROFILE
        },
        qcom_smb5::Charge {
            current_ma: 2050,
            ..PROFILE
        },
        qcom_smb5::Charge {
            recharge: Recharge::Voltage(4100),
            ..PROFILE
        },
        qcom_smb5::Charge {
            termination: Some(Termination {
                high_ma: 0,
                low_ma: 1,
            }),
            ..PROFILE
        },
    ] {
        assert!(s.run(c.configure(&mut b, &s, p)).is_err());
    }
    assert!(s.run(c.usb(&mut b, &s, Input::Current(2510))).is_err());
    assert!(
        s.run(c.allowance(&mut b, &s, Allowance::Fixed(15000)))
            .is_err()
    );
    assert!(
        s.run(c.typec(&mut b, &s, Role::Source, Rp::A3, false))
            .is_err()
    );
    assert_eq!(b.log.len(), 0);
    assert_eq!(Pages::consecutive(Peripheral::new(2, 250).unwrap()), None);
    let mut cfg = CONFIG;
    cfg.pages.dc = cfg.pages.usb;
    assert_eq!(
        s.run(Controller::new(cfg).start(&mut b, &s)),
        Err(Error::Invalid(Invalid::Pages))
    );
}
#[test]
fn stuck_limit() {
    let (s, mut b, mut c) = setup();
    page(&mut b, BANK.charger).regs[0x42] = 1;
    page(&mut b, BANK.charger).stuck = Some(0x70);
    assert_eq!(
        s.run(c.configure(&mut b, &s, PROFILE)),
        Err(Error::Device(Fault::Readback(0x70)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.profile(), None);
    let charger = page(&mut b, BANK.charger);
    assert_eq!(charger.regs[0x42], 0);
    charger.stuck = None;
    s.run(c.stop(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.configure(&mut b, &s, PROFILE)).unwrap();
    page(&mut b, BANK.charger).regs[0x61] = 100;
    assert_eq!(
        s.run(c.enable(&mut b, &s, true)),
        Err(Error::Device(Fault::Readback(0x61)))
    );
}
#[test]
fn faults() {
    let (s, mut b, mut c) = setup();
    s.run(c.configure(&mut b, &s, PROFILE)).unwrap();
    for (location, offset, value) in [
        (BANK.battery, 0x10, 0x20),
        (BANK.charger, 7, 2),
        (BANK.charger, 13, 8),
        (BANK.misc, 9, 8),
        (BANK.typec, 11, 0x80),
        (BANK.dcdc, 11, 0),
    ] {
        let old = page(&mut b, location).regs[offset];
        page(&mut b, location).regs[offset] = value;
        assert!(matches!(
            s.run(c.enable(&mut b, &s, true)),
            Err(Error::Device(_))
        ));
        assert_eq!(page(&mut b, BANK.charger).regs[0x42], 0);
        page(&mut b, location).regs[offset] = old;
    }
}
#[test]
fn ports() {
    let (s, mut b, mut c) = setup();
    page(&mut b, BANK.typec).regs[0x70] = 1;
    assert_eq!(
        s.run(c.typec(&mut b, &s, Role::TrySink, Rp::Default, true)),
        Err(Error::Unsupported(Unsupported::Micro))
    );
    page(&mut b, BANK.typec).regs[0x70] = 0;
    s.run(c.typec(&mut b, &s, Role::TrySink, Rp::A1_5, true))
        .unwrap();
    let cc = page(&mut b, BANK.typec);
    assert_eq!((cc.regs[0x44], cc.regs[0x52], cc.regs[0x60]), (16, 1, 0x44));
    cc.regs[0xb] = 0x49;
    cc.regs[8] = 4;
    let p = s.run(c.port(&mut b, &s)).unwrap();
    assert_eq!(p.partner, Partner::PoweredCable);
    assert_eq!(p.orientation, Some(Orientation::Cc1));
    s.run(c.vconn(&mut b, &s, true)).unwrap();
    assert_eq!(page(&mut b, BANK.typec).regs[0x46], 7);
    s.run(c.vconn(&mut b, &s, false)).unwrap();
    let cc = page(&mut b, BANK.typec);
    cc.regs[0xb] = 11;
    cc.regs[6] = 2;
    assert_eq!(
        s.run(c.port(&mut b, &s)).unwrap().partner,
        Partner::Source(Rp::A3)
    );
    s.run(c.swapping(&mut b, &s, true)).unwrap();
    assert_eq!(page(&mut b, BANK.typec).regs[0x48], 7);
    s.run(c.swapping(&mut b, &s, false)).unwrap();
    assert_eq!(page(&mut b, BANK.typec).regs[0x48], 0);
    page(&mut b, BANK.typec).unplug = Some(0);
    assert_eq!(
        s.run(c.port(&mut b, &s)),
        Err(Error::Device(Fault::Unstable))
    );
    assert_eq!(
        s.run(c.vconn(&mut b, &s, true)),
        Err(Error::Invalid(Invalid::Port))
    );
}
#[test]
fn usb() {
    let (s, mut b, mut c) = setup();
    s.run(c.detection(&mut b, &s, true)).unwrap();
    assert_eq!(s.run(c.detect(&mut b, &s)), Ok(Adapter::Bc(Charger::Sdp)));
    for (current, bits) in [
        (Standard::Usb2Low, 0),
        (Standard::Usb3Low, 4),
        (Standard::Usb2High, 2),
        (Standard::Usb3High, 6),
    ] {
        s.run(c.usb(&mut b, &s, Input::Standard(current))).unwrap();
        let usb = page(&mut b, BANK.usb);
        assert_eq!(
            (usb.regs[0x66], usb.regs[0x42], usb.regs[0x65]),
            (bits, 1, 0)
        );
    }
    s.run(c.usb(&mut b, &s, Input::Current(2000))).unwrap();
    let usb = page(&mut b, BANK.usb);
    assert_eq!(
        (
            usb.regs[0x66],
            usb.regs[0x42],
            usb.regs[0x65],
            usb.regs[0x70]
        ),
        (1, 0, 16, 40)
    );
    assert_eq!(
        s.run(c.otg(&mut b, &s, 1000)),
        Err(Error::Invalid(Invalid::Conflict))
    );
    s.run(c.usb(&mut b, &s, Input::Suspend)).unwrap();
    s.run(c.otg(&mut b, &s, 1500)).unwrap();
    assert_eq!(page(&mut b, BANK.dcdc).regs[0x52], 2);
    assert!(s.run(c.usb(&mut b, &s, Input::Automatic(500))).is_err());
    s.run(c.otg(&mut b, &s, 0)).unwrap();
    s.run(c.dc(&mut b, &s, 900)).unwrap();
    assert_eq!(page(&mut b, BANK.dcdc).regs[0x8c], 18);
}
#[test]
fn thresholds() {
    let (s, mut b, mut c) = setup();
    let cfg = Aicl {
        usb_mv: 4300,
        continuous_mv: 5600,
        periodic: true,
        adc: true,
        suspend: false,
    };
    s.run(c.aicl(&mut b, &s, cfg)).unwrap();
    s.run(c.trigger_aicl(&mut b, &s, true)).unwrap();
    assert_eq!(s.run(c.wait_aicl(&mut b, &s)), Ok(500));
    let usb = page(&mut b, BANK.usb);
    assert_eq!(
        (usb.regs[0x80], usb.regs[0x81], usb.regs[0x84]),
        (0x1c, 3, 16)
    );
    s.run(c.allowance(&mut b, &s, Allowance::for_pps(9100, false).unwrap()))
        .unwrap();
    assert_eq!(page(&mut b, BANK.usb).regs[0x84], 28);
    assert_eq!(page(&mut b, BANK.usb).regs[0x44], 8);
    s.run(c.allowance(&mut b, &s, Allowance::Fixed(5000)))
        .unwrap();
    assert_eq!(page(&mut b, BANK.usb).regs[0x44], 1);
}
#[test]
fn timeouts() {
    let (s, mut b, mut c) = setup();
    page(&mut b, BANK.dcdc).busy = None;
    page(&mut b, BANK.usb).busy = None;
    s.run(c.detection(&mut b, &s, true)).unwrap();
    assert!(matches!(
        s.run_within(ms(2100), c.detect(&mut b, &s)).unwrap(),
        Err(Error::Timeout {
            waiting_for: Wait::Apsd,
            ..
        })
    ));
    assert!(matches!(
        s.run_within(ms(1600), c.wait_aicl(&mut b, &s)).unwrap(),
        Err(Error::Timeout {
            waiting_for: Wait::Aicl,
            ..
        })
    ));
}
#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let hal = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.configure(&mut b, &hal, PROFILE);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.enable(&mut b, &hal, true);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.force_recharge(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("force recharge {}", size_of_val(&f));
    }
    {
        let f = c.port(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("port {}", size_of_val(&f));
    }
    {
        let f = c.usb(&mut b, &hal, Input::Current(1500));
        hw::testing::assert_send(&f);
        println!("usb {}", size_of_val(&f));
    }
    {
        let f = c.detect(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("detect {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn limit(ma:u16){
        let bits=wire::encode(ma,0,8000,50);
        prop_assert_eq!(bits.is_ok(),ma<=8000&&ma.is_multiple_of(50));
        if let Ok(raw)=bits{prop_assert_eq!(u16::from(raw)*50,ma);}
    }
    #[test]
    fn current(ma in -10000i16..=10000){
        let bytes=Termination{high_ma:ma,low_ma:ma}.bytes().unwrap();
        let word=i16::from_be_bytes([bytes[0],bytes[1]]);
        prop_assert_eq!(i32::from(word),i32::from(ma)*32767/10000);
    }
    #[test]
    fn role(misc:u8,sink:u8,src:u8){
        let p=Port::decode(misc,sink,src,0);
        prop_assert_eq!(p.orientation.is_some(),misc%2==1);
        if let Ok(bits)=p.vconn_bits(){prop_assert_eq!(bits,if misc&2==0{7}else{3});}
    }
    #[test]
    fn threshold(raw in 0u8..48){
        let mv=4000+u16::from(raw.min(16))*100+u16::from(raw.saturating_sub(16))*200;
        prop_assert_eq!(Aicl::threshold(raw),Some(mv));
        prop_assert_eq!(Aicl::continuous(mv),Ok(raw));
    }
}
