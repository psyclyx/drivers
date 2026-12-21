//! Hardware write protection, threshold ordering and live faults.
use core::pin::pin;
use hw::{exec::step, time::ms};
use i2c_model::SimI2c;
use max77779::{
    Charger, Error, Fault,
    charger::ChargeState,
    protection::{Overcurrent, Timeouts, WirelessLimit, cop, topoff, warning},
};
use max77779_model::{ByteBank, Bytes, CHG, LIMITS, ModelConfig};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const CONFIG: Overcurrent = Overcurrent {
    warn_ua: 420_000,
    limit_ua: 1_100_000,
    debounce: 5,
    watchdog: true,
    enable: true,
};
fn setup() -> (Sim<FlatRegs>, Charger, SimI2c) {
    (
        Sim::new(FlatRegs::new(4), DMA_BASE),
        Charger::new(CHG),
        SimI2c::new(ModelConfig::default().bus()),
    )
}
fn bank(b: &mut SimI2c) -> &mut Bytes {
    &mut b.bus.target_mut::<ByteBank>(CHG).unwrap().device
}
#[test]
fn transactions() {
    let (s, mut c, mut b) = setup();
    let regs = &mut bank(&mut b).reg;
    regs[0xc2] = 0x81;
    regs[0xbf] = 0xc0;
    s.run(c.watchdog(&mut b, &s, true)).unwrap();
    assert_eq!(bank(&mut b).reg[0xcb], 1);
    assert_eq!(bank(&mut b).reg[0xc2], 0x81);
    s.run(c.topoff(&mut b, &s, 250, 1200)).unwrap();
    assert_eq!(bank(&mut b).reg[0xbf], 0xd2);
    bank(&mut b).ignore_next(0xcb);
    assert_eq!(
        s.run(c.watchdog(&mut b, &s, false)),
        Err(Error::Device(Fault::Mismatch(0xcb)))
    );
    assert_eq!(bank(&mut b).reg[0xc2], 0x81);
    bank(&mut b).ignore_next(0xc2);
    assert_eq!(
        s.run(c.watchdog(&mut b, &s, false)),
        Err(Error::Device(Fault::Mismatch(0xc2)))
    );
    assert_eq!(bank(&mut b).reg[0xcb], 1);
    s.run(c.high_headroom(&mut b, &s, true)).unwrap();
    assert_eq!(bank(&mut b).reg[0xc8] & 0x18, 0x10);
}
#[test]
fn increasing_and_decreasing() {
    let (s, mut c, mut b) = setup();
    s.run(c.set_overcurrent(&mut b, &s, CONFIG)).unwrap();
    let status = s.run(c.overcurrent(&mut b, &s)).unwrap();
    assert_eq!(status.config, CONFIG);
    assert!(!status.warning && !status.alert);
    s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
    assert!(s.run(c.set_overcurrent(&mut b, &s, CONFIG)).is_err());
    for (ua, order) in [(800_000, [0x22, 0x23, 0xbe]), (400_000, [0xbe, 0x22, 0x23])] {
        bank(&mut b).writes.clear();
        let start = s.now();
        s.run(c.set_current(&mut b, &s, ua, Timeouts::LINUX))
            .unwrap();
        assert_eq!(s.now().since(start), ms(16));
        assert_eq!(
            bank(&mut b)
                .writes
                .iter()
                .map(|&(reg, _)| reg)
                .collect::<Vec<_>>(),
            order
        );
        assert_eq!(c.state(), ChargeState::Charging);
    }
    assert!(
        s.run(c.set_current(&mut b, &s, 1_090_000, Timeouts::LINUX))
            .is_err()
    );
    bank(&mut b).current(430_000);
    assert!(s.run(c.overcurrent(&mut b, &s)).unwrap().warning);
    assert_eq!(s.run(c.pending(&mut b, &s)).unwrap(), 0x1000);
    bank(&mut b).current(1_200_000);
    assert_eq!(s.run(c.pending(&mut b, &s)).unwrap(), 0x3000);
    assert_eq!(
        s.run(c.set_current(&mut b, &s, 400_000, Timeouts::LINUX)),
        Err(Error::Device(Fault::Overcurrent))
    );
    s.run(c.stop(&mut b, &s)).unwrap();
    s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
    assert_eq!(
        s.run(c.enable(&mut b, &s)),
        Err(Error::Device(Fault::Overcurrent))
    );
}
#[test]
fn cancel_then_stop() {
    let (s, mut c, mut b) = setup();
    s.run(c.set_overcurrent(&mut b, &s, CONFIG)).unwrap();
    s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
    let before = bank(&mut b).reg[0xbe];
    {
        let f = pin!(c.set_current(&mut b, &s, 800_000, Timeouts::LINUX));
        assert!(step(f).is_pending());
    }
    assert_eq!(bank(&mut b).reg[0xbe], before);
    assert_eq!(c.state(), ChargeState::Programming);
    assert!(s.run(c.enable(&mut b, &s)).is_err());
    s.run(c.stop(&mut b, &s)).unwrap();
}
#[test]
fn send() {
    let mut chg = Charger::new(CHG);
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    {
        let f = chg.set_current(&mut bus, &hw::NopHal, 400_000, Timeouts::LINUX);
        hw::testing::assert_send(&f);
        println!("current {}", size_of_val(&f));
    }
    {
        let f = chg.watchdog(&mut bus, &hw::NopHal, true);
        hw::testing::assert_send(&f);
        println!("watchdog {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn units(ua in 200_000u32..=4_000_000,ma in 150u16..=500,secs in 0u16..=4200){
        prop_assert_eq!(u32::from(cop(ua).unwrap()),ua*2/1000);
        prop_assert_eq!(u32::from(warning(ua).unwrap()),ua*21/10_000);
        let code=topoff(ma,secs).unwrap();
        prop_assert_eq!(u16::from(code&7),(ma-150)/50);
        prop_assert_eq!(u16::from(code>>3),secs/600);
    }
    #[test]
    fn limit(old:u32,measured:u32,limited:bool,max:u32){
        let cfg=WirelessLimit::linux(max);
        let target=measured.saturating_add(50_000);
        let want=if old==0{target}else if limited{old.saturating_add(25_000)}else{old.min(target)};
        prop_assert_eq!(cfg.vote(old,measured,limited),want.min(max));
    }
}
