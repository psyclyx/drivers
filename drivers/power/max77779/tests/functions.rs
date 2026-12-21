//! PMIC, gauge, charging and storage through simulated bus events.
use gpio::{Bias, Trigger};
use hw::time::ms;
use i2c::Addr;
use i2c_model::SimI2c;
use max77779::{
    Charger, Controller, Debounce, Direction, Error, Fault, Gauge, Input, Invalid, Pin, Scratch,
    Sense, Source, State, Timeouts, Unsupported, Wait,
    calibration::Retries,
    charger::{self, ChargeState, Phase},
    wire,
};
use max77779_model::{
    ByteBank, Bytes, CHG, FG, Fault as Inject, LIMITS, ModelConfig, NV, PMIC, SP, WordBank, Words,
    pack,
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn setup() -> (Sim<FlatRegs>, SimI2c, Gauge) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(ModelConfig::default().bus()),
        Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX),
    )
}
fn bytes(b: &mut SimI2c, addr: Addr) -> &mut Bytes {
    &mut b.bus.target_mut::<ByteBank>(addr).unwrap().device
}
fn words(b: &mut SimI2c, addr: Addr) -> &mut Words {
    &mut b.bus.target_mut::<WordBank>(addr).unwrap().device
}

#[test]
fn identity() {
    let (s, mut b, _) = setup();
    let mut p = Controller::new(PMIC);
    assert!(s.run(p.pending(&mut b, &s)).is_err());
    bytes(&mut b, PMIC.addr).reg[0] = 0x59;
    assert_eq!(
        s.run(p.start(&mut b, &s)),
        Err(Error::Unsupported(Unsupported::Id(0x59)))
    );
    assert_eq!(p.state(), State::Failed);
    assert_eq!(bytes(&mut b, PMIC.addr).writes, []);
}
#[test]
fn gpio_irq() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(
        ModelConfig {
            pending: 0x23,
            gpio: 0x84,
            por: false,
        }
        .bus(),
    );
    let mut p = Controller::new(PMIC);
    let id = s.run(p.start(&mut b, &s)).unwrap();
    assert_eq!(id.firmware, (3, 8));
    assert!(Pin::new(8).is_none());
    let pin = Pin::new(2).unwrap();
    let irq = Direction::Input(Debounce::Ms15, Some(Trigger::Both));
    s.run(p.configure(&mut b, &s, pin, irq, Bias::Down))
        .unwrap();
    let regs = &bytes(&mut b, PMIC.addr).reg;
    assert_eq!((regs[0xef], regs[0xe9], regs[0xea]), (0xe4, 0, 4));
    assert_eq!(
        s.run(p.set(&mut b, &s, pin, true)),
        Err(Error::Invalid(Invalid::Pin))
    );
    assert!(b.bus.irq_asserted(PMIC.addr));
    let pending = s.run(p.pending(&mut b, &s)).unwrap();
    assert_eq!(pending, Source::Gauge.bit() | Source::Gpio.bit());
    assert_eq!(s.run(p.gpio_pending(&mut b, &s)).unwrap(), 0x84);
    s.run(p.gpio_ack(&mut b, &s, pin.bit())).unwrap();
    assert_eq!(s.run(p.gpio_pending(&mut b, &s)).unwrap(), 128);
    s.run(p.ack(&mut b, &s, 0xff)).unwrap();
    assert!(b.bus.irq_asserted(PMIC.addr));
    assert_eq!(s.run(p.pending(&mut b, &s)).unwrap(), Source::Gpio.bit());
    s.run(p.gpio_ack(&mut b, &s, 128)).unwrap();
    s.run(p.ack(&mut b, &s, Source::Gpio.bit())).unwrap();
    assert!(!b.bus.irq_asserted(PMIC.addr));
    s.run(p.unmask(&mut b, &s, 1)).unwrap();
    assert_eq!(s.run(p.pending(&mut b, &s)).unwrap(), 1);
    s.run(p.configure(&mut b, &s, pin, Direction::Output(true), Bias::Up))
        .unwrap();
    assert!(s.run(p.level(&mut b, &s, pin)).unwrap());
    s.run(p.set(&mut b, &s, pin, false)).unwrap();
    assert!(!s.run(p.level(&mut b, &s, pin)).unwrap());
    assert_eq!(bytes(&mut b, PMIC.addr).reg[0xea], 0);
    s.run(p.stop(&mut b, &s)).unwrap();
    assert_eq!(bytes(&mut b, PMIC.addr).reg[0x24], 0xff);
}
#[test]
fn signed_units_and_counter() {
    let (s, mut b, mut gauge) = setup();
    assert!(Sense::new(0).is_none());
    let v = s.run(gauge.sample(&mut b, &s)).unwrap();
    assert_eq!(
        (v.voltage, v.avg_voltage, v.ocv),
        (4_000_000, 3_906_250, 4_062_500)
    );
    assert_eq!(
        (v.current, v.avg_current, v.temperature),
        (-100_000, -50_000, -25)
    );
    assert_eq!((v.charge, v.full, v.soc), (3_150_000, 5_000_000, 0x3e80));
    assert_eq!((v.empty, v.time_to_full), (Some(1350), None));
    words(&mut b, FG).reg[0x4d] = 2;
    assert_eq!(s.run(gauge.sample(&mut b, &s)).unwrap().charge, 3_165_000);
    words(&mut b, FG).reg[0x4d] = 65530;
    assert_eq!(s.run(gauge.sample(&mut b, &s)).unwrap().charge, 3_145_000);
    words(&mut b, FG).inject(Some(Inject::Remove));
    assert_eq!(
        s.run(gauge.sample(&mut b, &s)),
        Err(Error::Device(Fault::Missing))
    );
    words(&mut b, FG).inject(None);
    words(&mut b, FG).reg[0] = 0;
    assert_eq!(s.run(gauge.sample(&mut b, &s)).unwrap().charge, v.charge);
}
#[test]
fn boot_and_model() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(
        ModelConfig {
            por: true,
            ..ModelConfig::default()
        }
        .bus(),
    );
    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let model = pack();
    assert_eq!(
        s.run(gauge.sample(&mut b, &s)),
        Err(Error::Device(Fault::Reset))
    );
    words(&mut b, FG).reg[0xe0] = 0x586;
    s.run(gauge.mask(&mut b, &s, 0x400)).unwrap();
    s.run(gauge.ack(&mut b, &s, 0x182)).unwrap();
    assert_eq!(s.run(gauge.pending(&mut b, &s)).unwrap(), 0x406);
    assert_eq!(words(&mut b, FG).reg[0xff], 0x10e);
    s.run_within(
        ms(600),
        gauge.load(&mut b, &s, NV, (2, 5), &model, Retries::LINUX),
    )
    .unwrap()
    .unwrap();
    assert_eq!(words(&mut b, FG).reg[0xff], 0x10e);
    assert_eq!(words(&mut b, FG).locks, 6);
    assert_eq!(&words(&mut b, FG).reg[128..160], &model.ocv);
    assert_eq!(words(&mut b, FG).reg[0xe0], 0x404);
    assert_eq!(words(&mut b, NV).reg[0x9e], 1);
    assert_eq!(words(&mut b, NV).reg[0xbb], 0x901);
    assert_eq!(words(&mut b, NV).reg[0xa6], model.learned.rcomp0);
    let learn = s.run(gauge.learned(&mut b, &s, NV)).unwrap();
    assert_eq!(
        (learn.rcomp0, learn.tempco),
        (model.learned.rcomp0, model.learned.tempco)
    );
    assert_eq!(s.run(gauge.sample(&mut b, &s)).unwrap().cycles, 56);
}
#[test]
fn failed_calibration() {
    for (target, fault) in [
        (FG, Inject::Reject(0x8a)),
        (NV, Inject::Reject(0xa4)),
        (FG, Inject::Corrupt),
        (FG, Inject::Loading),
        (FG, Inject::Reset),
    ] {
        let (s, mut b, mut gauge) = setup();
        words(&mut b, FG).reg[0xe0] = 2;
        words(&mut b, target).inject(Some(fault));
        let e = s
            .run_within(
                ms(1400),
                gauge.load(&mut b, &s, NV, (3, 8), &pack(), Retries::LINUX),
            )
            .unwrap()
            .unwrap_err();
        match fault {
            Inject::Reject(_) => assert!(matches!(e, Error::Device(Fault::Bus(_)))),
            Inject::Corrupt => assert_eq!(e, Error::Device(Fault::Model)),
            Inject::Loading => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Load,
                    ..
                }
            )),
            Inject::Reset => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Reset,
                    ..
                }
            )),
            _ => unreachable!(),
        }
        assert_eq!(words(&mut b, FG).reg[0xff], 0x10e);
        assert_eq!(words(&mut b, FG).reg[2], 0x901);
        assert_eq!(
            s.run(gauge.sample(&mut b, &s)),
            Err(Error::Device(Fault::Reset))
        );
        words(&mut b, target).inject(None);
        s.run(gauge.load(&mut b, &s, NV, (3, 8), &pack(), Retries::LINUX))
            .unwrap();
        assert_eq!(words(&mut b, NV).reg[0x9e], 0x8001);
        s.run(gauge.sample(&mut b, &s)).unwrap();
    }
}
#[test]
fn waits() {
    let (s, mut b, mut gauge) = setup();
    words(&mut b, FG).inject(Some(Inject::Busy));
    assert!(matches!(
        s.run_within(ms(220), gauge.sample(&mut b, &s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        }))
    ));
    words(&mut b, FG).reg[0x40] = 0x80;
    assert!(matches!(
        s.run_within(
            ms(220),
            gauge.load(&mut b, &s, NV, (3, 9), &pack(), Retries::LINUX)
        ),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Boot,
            ..
        }))
    ));
    assert_eq!(words(&mut b, FG).locks, 0);
}
#[test]
fn charging() {
    let (s, mut b, _) = setup();
    let mut c = Charger::new(CHG);
    let mut limits = LIMITS;
    for input in [Input::Wired, Input::Wireless] {
        limits.input = input;
        s.run(c.configure(&mut b, &s, limits)).unwrap();
        assert_eq!(c.state(), ChargeState::Ready);
        let reg = &bytes(&mut b, CHG).reg;
        match input {
            Input::Wired => assert_eq!((reg[0xc5], reg[0xc8]), (0x93, 0xa8)),
            Input::Wireless => assert_eq!((reg[0xc6], reg[0xc8]), (0x13, 0xc8)),
        }
        assert_eq!((reg[0xbe], reg[0xc0]), (5, 10));
        s.run(c.enable(&mut b, &s)).unwrap();
        s.run(c.kick(&mut b, &s)).unwrap();
        assert_eq!(s.run(c.status(&mut b, &s)).unwrap().phase, Phase::Current);
        s.run(c.stop(&mut b, &s)).unwrap();
        assert_eq!(bytes(&mut b, CHG).reg[0xbc], 4);
    }
    s.run(c.mask(&mut b, &s, 0x1020)).unwrap();
    bytes(&mut b, CHG).reg[0xb0..0xb2].copy_from_slice(&[0x24, 0x10]);
    assert_eq!(s.run(c.pending(&mut b, &s)).unwrap(), 0x1024);
    s.run(c.ack(&mut b, &s, 4)).unwrap();
    assert_eq!(s.run(c.pending(&mut b, &s)).unwrap(), 0x1020);
    assert!(!b.bus.irq_asserted(CHG));
}
#[test]
fn refuse_charge() {
    let (s, mut b, _) = setup();
    let mut c = Charger::new(CHG);
    for mode in [0x24, 0xa, 0xf] {
        bytes(&mut b, CHG).reg[0xbc] = mode;
        assert_eq!(
            s.run(c.configure(&mut b, &s, LIMITS)),
            Err(Error::Unsupported(Unsupported::Mode(mode)))
        );
        assert_eq!(bytes(&mut b, CHG).writes, []);
    }
    bytes(&mut b, CHG).reg[0xbc] = 5;
    bytes(&mut b, CHG).ignore_next(0xc0);
    assert_eq!(
        s.run(c.configure(&mut b, &s, LIMITS)),
        Err(Error::Device(Fault::Mismatch(0xc0)))
    );
    assert_eq!(bytes(&mut b, CHG).reg[0xbc], 4);
    s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
    bytes(&mut b, CHG).reg[0xb7] = 0;
    assert_eq!(
        s.run(c.enable(&mut b, &s)),
        Err(Error::Device(Fault::Source))
    );
    assert_eq!(bytes(&mut b, CHG).reg[0xbc], 4);
}
#[test]
fn scratch() {
    let (s, mut b, _) = setup();
    let mut region = Scratch::new(SP, 253, 6).unwrap();
    assert!(Scratch::new(SP, 1023, 2).is_err());
    assert_eq!(
        s.run(region.write(&mut b, &s, 1, &[0; 6])),
        Err(Error::Invalid(Invalid::Range))
    );
    assert_eq!(b.bus.events().len(), 0);
    s.run(region.write(&mut b, &s, 0, &[1, 2, 3, 4, 5, 6]))
        .unwrap();
    let mut data = [0; 8];
    let whole = Scratch::new(SP, 0, 1024).unwrap();
    s.run(whole.read(&mut b, &s, 252, &mut data)).unwrap();
    assert_eq!(data, [0xaa, 1, 2, 3, 4, 5, 6, 0x55]);
    let cell = nvmem::Cell::bits(0, 6, 4, 40).unwrap();
    let val = 0x0054_3210_fedc;
    s.run(cell.write(&mut region, &mut b, &s, val)).unwrap();
    assert_eq!(s.run(cell.read(&mut region, &mut b, &s)), Ok(val));
    s.run(whole.read(&mut b, &s, 252, &mut data)).unwrap();
    assert_eq!(data, [0xaa, 0xc1, 0xed, 0x0f, 0x21, 0x43, 0x05, 0x55]);
    assert_eq!(
        s.run(
            nvmem::Cell::bytes(0x1_0000, 1)
                .unwrap()
                .write(&mut region, &mut b, &s, 0)
        ),
        Err(hw::Kind::Invalid)
    );
}
proptest! {
    #[test]
    fn limits(i in 100_000..=3_200_000u32,cc in 200_000..=4_000_000u32,v in 3_800_000..=4_550_000u32,raw in any::<u16>()){
        let input=u32::from(charger::input(i).unwrap());
        prop_assert!(if input<4{100_000<=i}else{125_000+25_000*(input-4)<=i},"encoded value exceeds requested limit");
        let code=u32::from(charger::current(cc).unwrap());
        prop_assert!(if code==60{cc==4_000_000}else{200_000+66_670*(code-3)<=cc},"encoded value exceeds requested limit");
        let cv=u32::from(charger::voltage(v).unwrap());
        prop_assert!(if cv<56{4_000_000+cv*10_000<=v}else{3_800_000+(cv-56)*100_000<=v},"encoded value exceeds requested limit");
        prop_assert_eq!(wire::voltage_uv(raw),u32::from(raw)*625/8);
    }
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let model = pack();
    let mut p = Controller::new(PMIC);
    let mut c = Charger::new(CHG);
    {
        let f = p.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = gauge.load(&mut b, &hal, NV, (3, 8), &model, Retries::LINUX);
        hw::testing::assert_send(&f);
        println!("load {}", size_of_val(&f));
    }
    {
        let f = gauge.sample(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("sample {}", size_of_val(&f));
    }
    {
        let f = c.configure(&mut b, &hal, LIMITS);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.enable(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
}

#[test]
fn capture() {
    use max77779::vimon::Monitor;
    use max77779_model::{Monitor as Device, VI};
    let (s, mut b, _) = setup();
    let mut vi = Monitor::new(VI);
    assert!(s.run(vi.start(&mut b, &s, 0, 4)).is_err());
    s.run(vi.start(&mut b, &s, 0x87, 64)).unwrap();
    assert!(b.bus.irq_asserted(VI));
    let m = &mut b
        .bus
        .target_mut::<i2c_model::Indexed<Device, 2>>(VI)
        .unwrap()
        .device;
    assert_eq!(m.triggers, 0x107);
    m.first = 493;
    assert!(s.run(vi.capture(&mut b, &s, &mut [0; 255])).is_err());
    assert!(!b.bus.irq_asserted(VI));
    let mut data = [0; 256];
    let block = s.run(vi.capture(&mut b, &s, &mut data)).unwrap();
    assert_eq!(block.reason, 0);
    assert_eq!(block.samples().len(), 64);
    assert!(block.exceeds(384));
    assert!(!block.exceeds(385));
    for (idx, pair) in block.samples().enumerate() {
        assert_eq!(usize::from(pair.voltage), (493 + idx * 2) % 496);
        assert_eq!(pair.current, i16::try_from((494 + idx * 2) % 496).unwrap());
    }
    s.run(vi.arm(&mut b, &s)).unwrap();
    assert!(b.bus.irq_asserted(VI));
    b.bus
        .target_mut::<i2c_model::Indexed<Device, 2>>(VI)
        .unwrap()
        .device
        .first = 496;
    assert!(matches!(
        s.run(vi.capture(&mut b, &s, &mut data)),
        Err(Error::Device(Fault::Capture))
    ));
    s.run(vi.stop(&mut b, &s)).unwrap();
}
