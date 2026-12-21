//! Comparator ordering, threshold retention and pack arbitration.
mod profile;
use hw::time::ms;
use profile::{MITIGATION, PLAN};
use proptest::prelude::*;
use qcom_smb5::{
    Controller, Error, Fault, Invalid, State,
    regs::{
        ADC_ENABLE, ADC_PULL, CHG_ENABLE, CHG_TEMP, DIE_HIGH, FCC, FLOAT_VOLTAGE, JEITA_EN,
        JEITA_HARD, JEITA_SOFT, SMB_HIGH, THERMREG_SRC,
    },
    regulation::{Band, Die, Mitigation, Zone},
};
use qcom_smb5_model::{BANK, CONFIG, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::TargetBus;
fn page(b: &mut TargetBus, p: Peripheral) -> &mut Page {
    b.target(p).unwrap()
}
fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = qcom_smb5_model::bus();
    let mut c = Controller::new(CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    (h, b, c)
}
#[test]
fn analog_handoff_and_calibration() {
    let (h, mut b, mut c) = setup();
    let battery = &mut page(&mut b, BANK.battery).regs;
    battery[ADC_ENABLE as usize] = 0x40;
    battery[ADC_PULL as usize] = 0x8f;
    let misc = &mut page(&mut b, BANK.misc).regs;
    misc[THERMREG_SRC as usize] = 0xe8;
    misc[DIE_HIGH as usize] = 0x4c;
    misc[DIE_HIGH as usize + 1] = 0x55;
    misc[SMB_HIGH as usize] = 0x32;
    misc[SMB_HIGH as usize + 1] = 0x20;
    page(&mut b, BANK.charger).regs[JEITA_EN as usize] = 0x82;
    h.run(c.thermal(&mut b, &h, MITIGATION, Some(PLAN.trips)))
        .unwrap();
    let read = h.run(c.analog(&mut b, &h)).unwrap();
    assert_eq!(read.channels, 0x56);
    assert_eq!(read.pulls, 0x6f);
    assert_eq!(read.sources, 0x77);
    assert_eq!(read.enable, 0x92);
    assert_eq!(read.trips, PLAN.trips);
    assert_eq!(read.die, 0x4c55);
    assert_eq!(read.smb, 0x3220);
    let curve = thermal::Curve::new(&[
        (0x5800, -5000),
        (0x4200, 5000),
        (0x2300, 42000),
        (0x1122, 50000),
    ])
    .unwrap();
    assert_eq!(Band::from_curve(curve, -5000, 50000), Ok(PLAN.trips.hard));
    assert_eq!(Band::from_curve(curve, 5000, 42000), Ok(PLAN.trips.soft));
    assert!(Band::from_curve(curve, -5001, 40000).is_err());
    assert!(Band::from_curve(curve, 42000, 5000).is_err());
    let sw = Mitigation {
        die: Die::Comparator,
        connector: false,
        skin: false,
        connector_pull: None,
        smb_pull: None,
    };
    h.run(c.thermal(&mut b, &h, sw, None)).unwrap();
    let after = h.run(c.analog(&mut b, &h)).unwrap();
    assert_eq!(after.sources, 0xe1);
    assert_eq!(after.channels, read.channels);
    assert_eq!(after.pulls, read.pulls);
}
#[test]
fn hysteresis_and_stale_qualification() {
    let (h, mut b, mut c) = setup();
    h.run(c.thermal(&mut b, &h, MITIGATION, Some(PLAN.trips)))
        .unwrap();
    for (status, zone, charge, band) in [
        (0, Zone::Normal, PLAN.normal, PLAN.trips.soft),
        (16, Zone::Cool, PLAN.cool, PLAN.release),
        (32, Zone::Warm, PLAN.warm, PLAN.release),
        (0, Zone::Normal, PLAN.normal, PLAN.trips.soft),
    ] {
        page(&mut b, BANK.charger).regs[CHG_TEMP as usize] = status;
        assert_eq!(h.run(c.regulate(&mut b, &h, PLAN)), Ok(zone));
        assert_eq!(c.profile(), Some(charge));
        assert_eq!(c.zone(), Some(zone));
        let chg = &page(&mut b, BANK.charger).regs;
        assert_eq!(&chg[0x94..0x98], &band.bytes());
        assert_eq!(chg[FCC as usize], (charge.current_ma / 50) as u8);
        assert_eq!(
            chg[FLOAT_VOLTAGE as usize],
            ((charge.float_mv - 3600) / 10) as u8
        );
        assert_eq!(chg[CHG_ENABLE as usize] & 1, 0);
        assert_eq!(chg[JEITA_EN as usize] & 31, 16);
        h.run(c.enable(&mut b, &h, true)).unwrap();
        h.run(c.enable(&mut b, &h, false)).unwrap();
        page(&mut b, BANK.charger).regs[CHG_TEMP as usize] = status ^ 16;
        assert_eq!(
            h.run(c.enable(&mut b, &h, true)),
            Err(Fault::Temperature(status ^ 16).into())
        );
        h.advance(ms(1));
    }
    page(&mut b, BANK.charger).regs[CHG_TEMP as usize] = 4;
    assert_eq!(
        h.run(c.regulate(&mut b, &h, PLAN)),
        Err(Fault::Temperature(4).into())
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.profile(), None);
    h.run(c.stop(&mut b, &h)).unwrap();
}
#[test]
fn limits_and_readback() {
    let (h, mut b, mut c) = setup();
    b.log.clear();
    let mut p = PLAN;
    p.cool.current_ma = 2000;
    assert_eq!(
        h.run(c.regulate(&mut b, &h, p)),
        Err(Error::Invalid(Invalid::Limit))
    );
    let mut malformed = PLAN.trips;
    malformed.hard.hot = malformed.soft.hot;
    assert_eq!(
        h.run(c.thermal(&mut b, &h, MITIGATION, Some(malformed))),
        Err(Invalid::Range.into())
    );
    assert_eq!(b.log.len(), 0);
    page(&mut b, BANK.charger).stuck = Some(JEITA_HARD + 2);
    assert_eq!(
        h.run(c.thermal(&mut b, &h, MITIGATION, Some(PLAN.trips))),
        Err(Fault::Readback(JEITA_HARD + 2).into())
    );
    assert_eq!(c.state(), State::Failed);
    page(&mut b, BANK.charger).stuck = None;
    h.run(c.start(&mut b, &h)).unwrap();
    h.run(c.thermal(&mut b, &h, MITIGATION, Some(PLAN.trips)))
        .unwrap();
    page(&mut b, BANK.charger).regs[JEITA_SOFT as usize] ^= 1;
    assert_eq!(
        h.run(c.regulate(&mut b, &h, PLAN)),
        Err(Fault::Readback(JEITA_SOFT).into())
    );
}
proptest! {
    #[test]
    fn all_sources(die in 0..3,skin in any::<bool>(),connector in any::<bool>()){
        let m=Mitigation{die:match die{0=>Die::External,1=>Die::Comparator,_=>Die::Adc},skin,connector,..MITIGATION};
        let(channels,sources)=m.bits();
        prop_assert_eq!(channels&16!=0,connector);
        prop_assert_eq!(channels&2!=0,skin);
        prop_assert_eq!(channels&4!=0,die==2);
        prop_assert_eq!(sources&128!=0,channels==0);
        prop_assert_eq!(sources&1!=0,die!=0);
    }
}
