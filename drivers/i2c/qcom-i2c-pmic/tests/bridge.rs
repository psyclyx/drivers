//! PMIC address routing, line isolation, sleep and recovery.
use hw::time::ms;
use i2c::{Addr, ErrorKind};
use i2c_model::{SimI2c, TargetBus};
use proptest::prelude::*;
use qcom_i2c_pmic::{
    Config, Controller, Error, Fault, Interrupts, Invalid, IrqConfig, Source, State, Trigger, regs,
    wire,
};
use qcom_i2c_pmic_model::{CONFIG, DOMAIN, Fault as Input, LINE, ModelConfig, Pmic, bus};
use spmi::Peripheral;

const ADDR: Addr = CONFIG.addresses[0];
type Bridge = Controller<SimI2c, 1>;
fn world() -> (sim::Sim<sim::FlatRegs>, Bridge, Interrupts<2>) {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    (
        s,
        Controller::new(SimI2c::new(bus()), CONFIG).unwrap(),
        Interrupts::new(DOMAIN).unwrap(),
    )
}
fn chip(b: &mut Bridge) -> &mut Pmic {
    b.bus_mut().bus.target_mut::<Pmic>(ADDR).unwrap()
}
#[test]
fn routes() {
    let (s, mut b, mut irq) = world();
    assert!(matches!(
        Controller::new(
            (),
            Config {
                addresses: [ADDR, ADDR]
            }
        ),
        Err(Error::Invalid(Invalid::Address))
    ));
    assert!(
        Controller::new(
            (),
            Config {
                addresses: [Addr::new(0x7f)]
            }
        )
        .is_err()
    );
    assert!(
        Interrupts::new(IrqConfig {
            pages: [1, 1],
            ..DOMAIN
        })
        .is_err()
    );
    let p = Peripheral::new(0, LINE.page).unwrap();
    assert_eq!(
        s.run(p.write(&mut b, &s, 0xff, &[1, 2])),
        Err(Invalid::Span.into())
    );
    assert_eq!(
        s.run(p.read(&mut b, &s, 0, &mut [])),
        Err(Invalid::Span.into())
    );
    assert_eq!(
        s.run(Peripheral::new(1, LINE.page).unwrap().byte(&mut b, &s, 0)),
        Err(Invalid::Address.into())
    );
    assert!(s.run(irq.mask(&mut b, &s, LINE, true)).is_err());
    assert_eq!(b.bus_mut().transfers, 0);
    s.run(p.write(&mut b, &s, 0xf8, &[0xff; 8])).unwrap();
    assert_eq!(s.run(p.byte(&mut b, &s, 0xff)), Ok(0xff));
    assert_eq!(chip(&mut b).log[0], (0x27f8, true, 0xff));
    chip(&mut b).vanish();
    assert_eq!(
        s.run(p.byte(&mut b, &s, 0xff)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    b.bus_mut().vanish();
    assert_eq!(s.run(p.byte(&mut b, &s, 0xff)), Err(Error::Gone));
}
#[test]
fn irq_masks_and_wake() {
    let (s, mut b, mut irq) = world();
    let p = Peripheral::new(0, LINE.page).unwrap();
    let other = Source { bit: 3, ..LINE };
    s.run(p.write(&mut b, &s, regs::EN_SET, &[0x40])).unwrap();
    chip(&mut b).inject(Input::NoAck);
    s.run(irq.start(&mut b, &s)).unwrap();
    assert_eq!(b.bus_mut().transfers, 4);
    s.run(irq.configure(&mut b, &s, LINE, Trigger::Rising, true))
        .unwrap();
    s.run(irq.configure(&mut b, &s, other, Trigger::Both, false))
        .unwrap();
    chip(&mut b).inject(Input::Levels {
        page: LINE.page,
        levels: 12,
    });
    assert!(b.bus_mut().bus.irq_asserted(ADDR));
    assert_eq!(s.run(irq.pending(&mut b, &s)), Ok([0, 12]));
    s.run(irq.ack(&mut b, &s, LINE)).unwrap();
    assert_eq!(s.run(irq.pending(&mut b, &s)), Ok([0, 8]));
    s.run(irq.mask(&mut b, &s, other, true)).unwrap();
    assert!(!b.bus_mut().bus.irq_asserted(ADDR));
    s.run(irq.mask(&mut b, &s, LINE, true)).unwrap();
    s.run(irq.suspend(&mut b, &s)).unwrap();
    assert_eq!(s.run(p.byte(&mut b, &s, regs::EN_SET)), Ok(4));
    assert_eq!(s.run(irq.pending(&mut b, &s)), Err(Invalid::State.into()));
    chip(&mut b).inject(Input::Latch(LINE));
    assert!(b.bus_mut().bus.irq_asserted(ADDR));
    s.run(irq.resume(&mut b, &s)).unwrap();
    assert_eq!(s.run(irq.pending(&mut b, &s)), Ok([0, 0]));
    s.run(irq.mask(&mut b, &s, LINE, false)).unwrap();
    assert_eq!(s.run(irq.pending(&mut b, &s)), Ok([0, 4]));
    s.run(irq.stop(&mut b, &s)).unwrap();
    assert_eq!(s.run(p.byte(&mut b, &s, regs::EN_SET)), Ok(0x40));
    assert_eq!(s.run(p.byte(&mut b, &s, regs::SET_TYPE)), Ok(0));
}
#[test]
fn multi_byte_summary() {
    const PAGES: [u8; 10] = [8, 6, 0x20, 0x21, 0x22, 0x23, 0x30, 0x26, 0x27, 0xfe];
    let (s, _, _) = world();
    let mut irq = Interrupts::new(IrqConfig {
        sid: 0,
        pages: PAGES,
        retries: DOMAIN.retries,
        timeouts: DOMAIN.timeouts,
        toggle_stat: false,
    })
    .unwrap();
    let dev = Pmic::new(
        ModelConfig {
            sid: 0,
            pages: &PAGES,
        },
        spmi_model::TargetBus::default(),
    );
    let mut b = Controller::new(SimI2c::new(TargetBus::new().with(ADDR, dev)), CONFIG).unwrap();
    s.run(irq.start(&mut b, &s)).unwrap();
    s.run(irq.configure(&mut b, &s, LINE, Trigger::High, false))
        .unwrap();
    chip(&mut b).inject(Input::Levels {
        page: LINE.page,
        levels: 4,
    });
    s.run(irq.ack(&mut b, &s, LINE)).unwrap();
    assert_eq!(s.run(irq.pending(&mut b, &s)).unwrap()[8], 4);
    chip(&mut b).inject(Input::Levels {
        page: LINE.page,
        levels: 0,
    });
    s.run(irq.ack(&mut b, &s, LINE)).unwrap();
    assert_eq!(s.run(irq.pending(&mut b, &s)), Ok([0; 10]));
}
#[test]
fn retry_limit_and_restore() {
    let (s, mut b, mut irq) = world();
    b.bus_mut().inject(i2c_model::Fault::Fail {
        kind: ErrorKind::NoAck,
        times: 4,
    });
    assert_eq!(
        s.run(irq.start(&mut b, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    assert_eq!(b.bus_mut().transfers, 4);
    s.run(irq.start(&mut b, &s)).unwrap();
    s.run(irq.configure(&mut b, &s, LINE, Trigger::Both, true))
        .unwrap();
    chip(&mut b).inject(Input::NoAck);
    assert!(s.run(irq.mask(&mut b, &s, LINE, true)).is_err());
    assert_eq!(irq.state(), State::Updating);
    s.run(irq.restore(&mut b, &s)).unwrap();
    chip(&mut b).inject(Input::Latch(LINE));
    assert_eq!(s.run(irq.pending(&mut b, &s)), Ok([0, 4]));
}
#[test]
fn interrupted_training() {
    let (s, mut b, _) = world();
    let mut irq = Interrupts::new(IrqConfig {
        toggle_stat: true,
        ..DOMAIN
    })
    .unwrap();
    let p = Peripheral::new(0, DOMAIN.pages[0]).unwrap();
    assert!(s.run_within(ms(1), irq.start(&mut b, &s)).is_none());
    assert_eq!(irq.state(), State::Updating);
    s.run(irq.restore(&mut b, &s)).unwrap();
    for r in [
        regs::INT_TEST,
        regs::INT_TEST_VAL,
        regs::LATCHED_STS,
        regs::EN_SET,
    ] {
        assert_eq!(s.run(p.byte(&mut b, &s, r)), Ok(0));
    }
    s.run(irq.stop(&mut b, &s)).unwrap();
    let t = s.now();
    s.run(irq.start(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(t), ms(50));
}
proptest! {
#[test]
fn packed(r in any::<u16>(),data in proptest::collection::vec(any::<u8>(),0..11),x in any::<u8>()){
let mut tmp=[0;10];
let actual=wire::write_frame(&mut tmp,r,&data);
if !data.is_empty()&&data.len()<=8&&usize::from(r&255)+data.len()<=256{
let mut expected=r.to_be_bytes().to_vec();expected.extend_from_slice(&data);prop_assert_eq!(actual,Some(expected.as_slice()));
}else{prop_assert!(actual.is_none());}
prop_assert_eq!(wire::summary(x),(0x50+x/8,1<<(x%8)));
prop_assert_eq!(wire::mask(x),(x<8).then(||1<<x));
}
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let mut b = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();

    let mut b = Controller::new(&mut b, CONFIG).unwrap();
    let mut irq = Interrupts::new(DOMAIN).unwrap();
    {
        let f = irq.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = irq.configure(&mut b, &hal, LINE, Trigger::Rising, true);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = irq.pending(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("pending {}", size_of_val(&f));
    }
    {
        let f = irq.stop(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

fn dropped(b: &mut Bridge, page: u8, reg: u8) {
    chip(b).inject(Input::Ignore(u16::from_be_bytes([page, reg])));
}
#[test]
fn dropped_sense_and_enable_are_recoverable() {
    let p = Peripheral::new(0, LINE.page).unwrap();
    for reg in [
        regs::EN_CLR,
        regs::SET_TYPE,
        regs::SET_TYPE + 1,
        regs::SET_TYPE + 2,
        regs::EN_SET,
    ] {
        let (s, mut b, mut irq) = world();
        s.run(p.write(&mut b, &s, regs::EN_SET, &[0x44])).unwrap();
        s.run(irq.start(&mut b, &s)).unwrap();
        dropped(&mut b, LINE.page, reg);
        assert_eq!(
            s.run(irq.configure(&mut b, &s, LINE, Trigger::Both, true)),
            Err(Fault::IrqConfig.into())
        );
        assert_eq!(irq.state(), State::Updating);
        assert_eq!(s.run(irq.pending(&mut b, &s)), Err(Invalid::State.into()));
        s.run(irq.restore(&mut b, &s)).unwrap();
        assert_eq!(s.run(p.byte(&mut b, &s, regs::EN_SET)), Ok(0x44));
        let mut sense = [0; 3];
        s.run(p.read(&mut b, &s, regs::SET_TYPE, &mut sense))
            .unwrap();
        assert_eq!(sense, [0; 3]);
        s.run(irq.suspend(&mut b, &s)).unwrap();
        assert_eq!(s.run(p.byte(&mut b, &s, regs::EN_SET)), Ok(0));
    }
}
#[test]
fn failed_mask_suspend_resume_and_handoff() {
    let (s, mut b, mut irq) = world();
    let p = Peripheral::new(0, LINE.page).unwrap();
    s.run(irq.start(&mut b, &s)).unwrap();
    s.run(irq.configure(&mut b, &s, LINE, Trigger::Rising, false))
        .unwrap();
    let fault = Err(Error::from(Fault::IrqConfig));
    dropped(&mut b, LINE.page, regs::EN_CLR);
    assert_eq!(s.run(irq.mask(&mut b, &s, LINE, true)), fault);
    s.run(irq.restore(&mut b, &s)).unwrap();
    dropped(&mut b, LINE.page, regs::EN_CLR);
    assert_eq!(s.run(irq.suspend(&mut b, &s)), fault);
    assert_eq!(irq.state(), State::Updating);
    s.run(irq.restore(&mut b, &s)).unwrap();
    s.run(irq.suspend(&mut b, &s)).unwrap();
    dropped(&mut b, LINE.page, regs::EN_SET);
    assert_eq!(s.run(irq.resume(&mut b, &s)), fault);
    dropped(&mut b, LINE.page, regs::EN_SET);
    assert_eq!(s.run(irq.restore(&mut b, &s)), fault);
    s.run(irq.restore(&mut b, &s)).unwrap();
    assert_eq!(s.run(p.byte(&mut b, &s, regs::EN_SET)), Ok(4));
    dropped(&mut b, LINE.page, regs::SET_TYPE);
    assert_eq!(s.run(irq.stop(&mut b, &s)), fault);
    assert_eq!(irq.state(), State::Updating);
    s.run(irq.stop(&mut b, &s)).unwrap();
    assert_eq!(s.run(p.byte(&mut b, &s, regs::EN_SET)), Ok(0));
    assert_eq!(s.run(p.byte(&mut b, &s, regs::SET_TYPE)), Ok(0));
}
