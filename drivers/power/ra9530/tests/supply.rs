//! Receiver calibration, negotiated budgets and source readback.
use charger::{Limits, Mode as Command, Point, Source};
use i2c_model::SimI2c;
use ra9530::{
    Controller, Error, Fault, Invalid, Mode, Receiver, State,
    firmware::Die,
    regs::{EPP_CUR_NEGOTIATED_POWER, FOD, ILIM, PROP_TX_ID, STATUS, VOUT_ON, VOUT_SET},
    supply::{Band, Supply, Tables},
};
use ra9530_model::{CONFIG, ModelConfig, RECEIVER, Radio};
use sim::{DMA_BASE, FlatRegs, Sim};
use thermal::Zones;
const LIMITS: Limits = Limits {
    max_uv: 20_000_000,
    max_ua: 2_000_000,
    max_uw: 30_000_000,
};
const BANDS: [Band<'static>; 2] = [
    Band {
        upper_uv: 16_500_000,
        bytes: &[1; 8],
    },
    Band {
        upper_uv: 20_000_000,
        bytes: &[2; 8],
    },
];
fn setup(mode: Mode) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut radio = Radio::new(ModelConfig::default());
    radio.set(PROP_TX_ID, 0x1234);
    let mut b = SimI2c::new(radio.bus());
    let mut c = Controller::new(CONFIG).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    if mode == Mode::Proprietary {
        h.run(c.high_power(&mut b, &h, 25_000, RECEIVER.capacitors))
            .unwrap();
    }
    h.run(c.receive(
        &mut b,
        &h,
        Receiver {
            profile: mode,
            ..RECEIVER
        },
    ))
    .unwrap();
    (h, b, c)
}
fn radio(b: &mut SimI2c) -> &mut Radio {
    b.bus.target_mut(CONFIG.addr).unwrap()
}
#[test]
fn firmware_and_signed_die() {
    let (h, mut b, c) = setup(Mode::Extended);
    let f = h.run(c.firmware(&mut b, &h)).unwrap();
    assert_eq!(f.otp.version, (3, 0x22));
    assert_eq!(f.sram.version, (0, 0));
    assert_eq!(&f.sram.date, b"Jan 02 2000\0");
    assert_eq!(&f.otp.time, b"09:45:00");
    radio(&mut b).set(ra9530::regs::DIE_TEMP, (-8_i16).cast_unsigned());
    assert_eq!(
        h.run(c.sample(&mut b, &h)).unwrap().cached_temperature(Die),
        Some(-8000)
    );
}
#[test]
fn extended_supply_exact_setting_and_restore() {
    let (h, mut b, mut c) = setup(Mode::Extended);
    let tables = Tables::new(RECEIVER.fod, &[]).unwrap();
    let mut supply = h
        .run(Supply::bind(&mut c, &mut b, &h, LIMITS, tables))
        .unwrap();
    let env = supply.window().unwrap();
    assert_eq!(env.limits.max_uw, 10_000_000);
    assert_eq!(env.limits.max_ua, 2_000_000);
    let fixed = supply.fixed();
    let next = Point {
        uv: 9_200_000,
        ua: 1_080_000,
    };
    for invalid in [
        Point {
            uv: 9_201_000,
            ..next
        },
        Point {
            ua: 1_080_100,
            ..next
        },
        Point {
            ua: 1_100_000,
            ..next
        },
    ] {
        assert_eq!(
            h.run(supply.set(&mut b, &h, Command::Programmable(invalid))),
            Err(Error::Invalid(Invalid::Limits))
        );
    }
    assert_eq!(
        h.run(supply.set(&mut b, &h, Command::Programmable(next))),
        Ok(next)
    );
    assert_eq!(radio(&mut b).word(VOUT_SET), 920);
    assert_eq!(radio(&mut b).word(ILIM), 1080);
    assert_eq!(h.run(supply.check(&mut b, &h)), Ok(next));
    assert_eq!(h.run(supply.set(&mut b, &h, Command::Fixed)), Ok(fixed));
    assert_eq!(radio(&mut b).word(VOUT_SET), 900);
}
#[test]
fn proprietary_bands_retain_hysteresis() {
    let (h, mut b, mut c) = setup(Mode::Proprietary);
    let tables = Tables::new(RECEIVER.fod, &BANDS).unwrap();
    let mut supply = h
        .run(Supply::bind(&mut c, &mut b, &h, LIMITS, tables))
        .unwrap();
    let base = FOD as usize;
    for (uv, bank) in [
        (16_240_000, 1),
        (16_540_000, 1),
        (16_600_000, 2),
        (16_410_000, 2),
        (16_390_000, 1),
    ] {
        let p = Point { uv, ua: 1_400_000 };
        assert_eq!(
            h.run(supply.set(&mut b, &h, Command::Programmable(p))),
            Ok(p)
        );
        assert_eq!(radio(&mut b).reg[base..base + 8], [bank; 8]);
    }
    h.run(supply.set(&mut b, &h, Command::Fixed)).unwrap();
    assert_eq!(&radio(&mut b).reg[base..base + 8], RECEIVER.fod);
}
#[test]
fn failure_invalidates_source_view() {
    for register in [
        PROP_TX_ID,
        EPP_CUR_NEGOTIATED_POWER,
        FOD,
        ILIM,
        VOUT_SET,
        STATUS,
    ] {
        let (h, mut b, mut c) = setup(Mode::Extended);
        let tables = Tables::new(RECEIVER.fod, &[]).unwrap();
        let mut supply = h
            .run(Supply::bind(&mut c, &mut b, &h, LIMITS, tables))
            .unwrap();
        let r = radio(&mut b);
        match register {
            EPP_CUR_NEGOTIATED_POWER => r.reg[register as usize] -= 1,
            STATUS => r.set(STATUS, VOUT_ON | 8),
            _ => r.reg[register as usize] ^= 1,
        }
        assert!(h.run(supply.check(&mut b, &h)).is_err());
        assert!(supply.window().is_err());
        assert_eq!(
            h.run(supply.set(&mut b, &h, Command::Fixed)),
            Err(Error::Invalid(Invalid::State))
        );
    }
}
#[test]
fn rejected_fod_and_over_budget() {
    let (h, mut b, mut c) = setup(Mode::Extended);
    assert_eq!(
        h.run(c.output(&mut b, &h, 10_000, 1100)),
        Err(Error::Device(Fault::Negotiation(20)))
    );
    assert_eq!(c.state(), State::Receiving);
    let wrong = Tables::new(&[0; 8], &[]).unwrap();
    assert!(matches!(
        h.run(Supply::bind(&mut c, &mut b, &h, LIMITS, wrong)),
        Err(Error::Device(Fault::Fod))
    ));
    assert!(Tables::new(&[], &[]).is_err());
    assert!(Tables::new(&[0; 9], &BANDS).is_err());
    assert!(Tables::new(&[0; 8], &[BANDS[1], BANDS[0]]).is_err());
    assert!(Tables::new(&[0; 8], &[BANDS[0]; 9]).is_err());
}

#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    let tables = Tables::new(RECEIVER.fod, &[]).unwrap();
    {
        let f = Supply::bind(&mut c, &mut b, &h, LIMITS, tables);
        hw::testing::assert_send(&f);
        println!("bind {}", size_of_val(&f));
    }
    {
        let f = c.firmware(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("firmware {}", size_of_val(&f));
    }
    let (hal, mut bus, mut client) = setup(Mode::Extended);
    let mut supply = hal
        .run(Supply::bind(&mut client, &mut bus, &hal, LIMITS, tables))
        .unwrap();
    let f = supply.set(&mut b, &h, Command::Fixed);
    hw::testing::assert_send(&f);
    println!("supply {}", size_of_val(&f));
}
