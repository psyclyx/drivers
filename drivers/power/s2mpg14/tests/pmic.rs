//! Driver and bank interaction, including shared enable registers.
use gpio::Bias;
use hw::time::us;
use i2c_model::SimI2c;
use proptest::prelude::*;
use s2mpg14::{
    Chip::{self, S2mpg14 as Main, S2mpg15 as Sub},
    Controller, Error, Invalid, Mode, Rail, State, Unsupported,
    bank::{GPIO, METER, PM, TOP},
    irq::{main, secondary},
    pins::Pin,
    supply::{Voltage, Warning},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

fn setup(chip: Chip) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(chip));
    let mut p = Controller::new(config(chip));
    assert_eq!(s.run(p.start(&mut b, &s)), Ok(0x21));
    (s, b, p)
}
#[test]
fn probe_and_restore() {
    for chip in [Main, Sub] {
        let (s, mut b, mut p) = setup(chip);
        let at = if chip == Main { 5 } else { 4 };
        assert_eq!(bank(&mut b.bus, TOP).reg[15], 0xf4);
        assert_eq!(p.state(), State::Running);
        let invalid = if chip == Main { 1 << 22 } else { 1 << 10 };
        assert_eq!(
            s.run(p.set_interrupts(&mut b, &s, invalid)),
            Err(Error::Invalid(Invalid::Mask))
        );
        assert_eq!(p.state(), State::Running);
        s.run(p.set_interrupts(&mut b, &s, 1)).unwrap();
        assert_eq!(bank(&mut b.bus, TOP).reg[15], 0xf6);
        assert_eq!(bank(&mut b.bus, PM).reg[at], 0xfe);
        bank(&mut b.bus, METER).refuse = Some(4);
        assert!(s.run(p.set_interrupts(&mut b, &s, 0)).is_err());
        assert_eq!(p.state(), State::Failed);
        assert_eq!(p.enabled(), 1);
        s.run(p.start(&mut b, &s)).unwrap();
        assert_eq!(bank(&mut b.bus, PM).reg[at], 0xfe);
        s.run(p.stop(&mut b, &s)).unwrap();
        assert_eq!(bank(&mut b.bus, TOP).reg[15], 0xf7);
        assert_eq!(bank(&mut b.bus, PM).reg[at], 0xff);
        assert_eq!(
            s.run(p.events(&mut b, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        let mut p = Controller::new(s2mpg14::Config {
            expected_revision: Some(9),
            ..config(chip)
        });
        let before = b.transfers;
        assert_eq!(
            s.run(p.start(&mut b, &s)),
            Err(Error::Unsupported(Unsupported::Id(0x21)))
        );
        assert_eq!(b.transfers, before + 1);
        b.vanish();
        assert_eq!(s.run(p.start(&mut b, &s)), Err(Error::Gone));
    }
}
#[test]
fn every_rail() {
    for chip in [Main, Sub] {
        let (s, mut b, mut p) = setup(chip);
        assert_eq!(chip.rails().len(), if chip == Main { 34 } else { 45 });
        for d in chip.rails() {
            assert_eq!(chip.descriptor(d.rail), Ok(d));
            let vr = usize::from(d.selector);
            let mr = usize::from(d.control);
            let regs = &mut bank(&mut b.bus, PM).reg;
            regs[vr] = 0x55;
            regs[mr] = 0xaa;
            let mut expected = *regs;
            let top = d.range.list(d.range.max_sel).unwrap();
            let req = Voltage {
                min_uv: top - 1,
                max_uv: top,
                rate: None,
            };
            let chosen = s.run(p.set_voltage(&mut b, &s, d.rail, req)).unwrap();
            expected[vr] |= d.range.max_sel as u8;
            assert_eq!(chosen.selector, d.range.max_sel);
            assert_eq!(bank(&mut b.bus, PM).reg, expected);
            for mode in [Mode::Normal, Mode::Off, Mode::Standby, Mode::Mif] {
                let before = s.now();
                let result = s.run(p.set_mode(&mut b, &s, d.rail, mode));
                if let Some(bits) = d.encode(mode) {
                    result.unwrap();
                    if mode != Mode::Off {
                        assert!(s.now().since(before) >= d.settle());
                    }
                    expected[mr] = (expected[mr] & !d.mask) | bits;
                    assert_eq!(s.run(p.mode(&mut b, &s, d.rail)), Ok(mode));
                    assert_eq!(s.run(p.voltage(&mut b, &s, d.rail)), Ok(chosen));
                } else {
                    assert_eq!(result, Err(Error::Invalid(Invalid::Mode)));
                }
                assert_eq!(bank(&mut b.bus, PM).reg, expected);
            }
            assert!(chip.scale(d.rail).is_ok());
        }
        assert!(chip.descriptor(Rail::Buck(0)).is_err());
        assert!(chip.descriptor(Rail::Ldo(30)).is_err());
    }
}
#[test]
fn ramps_and_protection() {
    let (s, mut b, mut p) = setup(Main);
    let before = s.now();
    let req = Voltage {
        min_uv: 700_001,
        max_uv: 710_000,
        rate: Some(5000),
    };
    let sel = s
        .run(p.set_voltage(&mut b, &s, Rail::Buck(1), req))
        .unwrap();
    assert_eq!(sel.uv, 706_250);
    assert!(s.now().since(before) >= us(102));
    assert_eq!(bank(&mut b.bus, PM).reg[0x18], 81);
    assert!(
        s.run(p.set_voltage(
            &mut b,
            &s,
            Rail::Buck(1),
            Voltage {
                rate: Some(0),
                ..req
            }
        ))
        .is_err()
    );
    let cfg = Warning {
        soft: false,
        enabled: true,
        count: true,
        mask_dvs: false,
        level: 5,
        debounce: 2,
    };
    s.run(p.warning(&mut b, &s, Rail::Buck(3), cfg)).unwrap();
    s.run(p.warning(&mut b, &s, Rail::Buck(7), cfg)).unwrap();
    assert_eq!(&bank(&mut b.bus, PM).reg[0xbc..=0xbd], &[0xc5, 0xc5]);
    assert_eq!(bank(&mut b.bus, PM).reg[0xc1], 10);
    s.run(p.low_battery(&mut b, &s, 5, 2, 3)).unwrap();
    assert_eq!(bank(&mut b.bus, PM).reg[0x16], 0x75);
    let (s, mut b, mut p) = setup(Sub);
    s.run(p.warning(&mut b, &s, Rail::Buck(2), cfg)).unwrap();
    s.run(p.warning(
        &mut b,
        &s,
        Rail::Buck(2),
        Warning {
            soft: true,
            debounce: 3,
            ..cfg
        },
    ))
    .unwrap();
    s.run(p.protection(&mut b, &s, &[0x66; 8])).unwrap();
    s.run(p.power_controls(&mut b, &s, &[0x11; 10])).unwrap();
    let regs = bank(&mut b.bus, PM).reg;
    assert_eq!(&regs[0xc7..=0xc9], &[0xc5, 0xc5, 11]);
    assert_eq!(&regs[0xb9..=0xc0], &[0x66; 8]);
    assert_eq!(&regs[0xa6..=0xaf], &[0x11; 10]);
}
#[test]
fn edges_and_power_history() {
    let (s, mut b, mut p) = setup(Main);
    let regs = &mut bank(&mut b.bus, PM).reg;
    regs[0] = 0x83;
    regs[4] = 1;
    regs[10] = 1;
    regs[12..=14].copy_from_slice(&[0x40, 0x55, 0x11]);
    bank(&mut b.bus, METER).reg[1] = 32;
    let event = s.run(p.events(&mut b, &s)).unwrap();
    assert_eq!(event.key, [Some(false), Some(true)]);
    assert_eq!(event.bits & main::MRB, main::MRB);
    assert_eq!(event.overcurrent(), 256);
    assert_eq!(event.power_warnings(), 2048);
    assert_eq!(s.run(p.events(&mut b, &s)).unwrap().bits, 0);
    let h = s.run(p.history(&mut b, &s)).unwrap();
    assert_eq!((h.on, h.off), (Some(0x40), 0x1155));
    let (s, mut b, mut p) = setup(Sub);
    bank(&mut b.bus, PM).reg[0..4].copy_from_slice(&[3, 0, 0, 128]);
    bank(&mut b.bus, METER).reg[..4].copy_from_slice(&[5, 0, 0xff, 128]);
    let event = s.run(p.events(&mut b, &s)).unwrap();
    assert_eq!(event.bits & secondary::HOT, secondary::HOT);
    assert_eq!(event.overcurrent(), 0x8000);
    assert_eq!(event.key, [None; 2]);
    assert_eq!(event.ntc(), (255, 128));
    assert_eq!(event.power_warnings(), 1);
}
#[test]
fn pins() {
    for chip in [Main, Sub] {
        let (s, mut b, mut p) = setup(chip);
        let n = chip.pins() - 1;
        let reg = if chip == Main { 10 } else { 17 };
        let status = if chip == Main { 4 } else { 7 };
        let input = Pin {
            output: None,
            bias: Bias::Up,
            strong: false,
            remote: 0,
        };
        bank(&mut b.bus, GPIO).reg[reg] = 0xff;
        s.run(p.pin(&mut b, &s, n, input)).unwrap();
        assert_eq!(bank(&mut b.bus, GPIO).reg[reg], 0x90);
        bank(&mut b.bus, GPIO).reg[status] = 1 << (n % 8);
        assert_eq!(s.run(p.get(&mut b, &s, n)), Ok(true));
        assert!(s.run(p.set(&mut b, &s, n, true)).is_err());
        s.run(p.pin(
            &mut b,
            &s,
            n,
            Pin {
                bias: Bias::Down,
                output: Some(true),
                strong: true,
                remote: 0,
            },
        ))
        .unwrap();
        assert_eq!(s.run(p.get(&mut b, &s, n)), Ok(true));
        s.run(p.set(&mut b, &s, n, false)).unwrap();
        assert_eq!(s.run(p.get(&mut b, &s, n)), Ok(false));
        assert_eq!(bank(&mut b.bus, GPIO).reg[reg], 0xcc);
        assert!(s.run(p.pin(&mut b, &s, n + 1, input)).is_err());
        s.run(p.pin_masks(&mut b, &s, 0xaa55)).unwrap();
        bank(&mut b.bus, GPIO).reg[1] = 1;
        assert_eq!(s.run(p.pin_events(&mut b, &s)), Ok(256));
        assert_eq!(s.run(p.pin_events(&mut b, &s)), Ok(0));
    }
}
proptest! {
    #[test]
    fn shared_fields(chip:bool,index:usize,byte:u8){
        let rails=if chip{Main}else{Sub}.rails();
        let d=rails[index%rails.len()];
        prop_assert_eq!(d.encode(d.decode(byte)),Some(byte&d.mask));
        let sel=u16::from(byte)&d.range.max_sel;
        let uv=d.range.list(sel).unwrap();
        prop_assert_eq!(d.range.exact(uv),Some(sel));
    }
}
