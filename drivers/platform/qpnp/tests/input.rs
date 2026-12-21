//! PON interrupt sampling, release debounce and lost presses.
use hw::{Kind, NopHal, testing::ZeroMmio, time::us};
use proptest::prelude::*;
use qpnp::{
    Controller, Error, Fault, Invalid, Keys, State,
    input::{Key, Report, Reporter},
    wire,
};
use qpnp_model::{KEYS, PON, Page, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::Injection;

#[test]
fn verify_pull_and_filter_before_reporting() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for offset in [0x70, 0x71] {
        let mut b = bus();
        let page = b.target::<Page>(PON).unwrap();
        page.set(0x70, 0xc0);
        page.set(0x71, 0xb0);
        page.inject(qpnp_model::Fault::Register(Injection::Ignore(offset)));
        let mut pon = Controller::new(KEYS);
        assert_eq!(
            h.run(pon.start(&mut b, &h)),
            Err(Error::Device(Fault::Key(offset)))
        );
        assert_eq!(pon.state(), State::Failed);
        assert_eq!(
            h.run(pon.keys(&mut b, &h)),
            Err(Error::Invalid(Invalid::State))
        );
        h.run(pon.start(&mut b, &h)).unwrap();
        let page = b.target::<Page>(PON).unwrap();
        assert_eq!((page.reg(0x70), page.reg(0x71)), (0xc3, 0xb8));
    }
}

#[test]
fn release_guard() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut pon = Controller::new(KEYS);
    assert!(matches!(
        h.run(pon.reporter(&mut b, &h, None)),
        Err(Error::Invalid(Invalid::State))
    ));
    h.run(pon.start(&mut b, &h)).unwrap();
    let mut r = h.run(pon.reporter(&mut b, &h, None)).unwrap();
    assert_eq!(r.period(), us(15_625));
    b.target::<Page>(PON).unwrap().set(0x10, 3);
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Ok(Report::Press)
    );
    assert_eq!(
        r.pressed(),
        Keys {
            power: true,
            resin: false
        }
    );
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Ok(Report::Quiet)
    );
    b.target::<Page>(PON).unwrap().set(0x10, 2);
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Ok(Report::Release)
    );
    let n = b.log.len();
    h.advance(us(15_624));
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Ok(Report::Quiet)
    );
    assert_eq!(b.log.len(), n);
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Resin)),
        Ok(Report::Press)
    );
    h.advance(us(1));
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Ok(Report::Tap)
    );
    assert_eq!(
        r.pressed(),
        Keys {
            power: false,
            resin: true
        }
    );
    pon.stop(&h);
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Err(Invalid::State.into())
    );
}
#[test]
fn gen3_pbs_and_retry() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let p = Peripheral::new(6, 0x13).unwrap();
    let mut b = bus().with(p, Page::new(p));
    b.target::<Page>(p).unwrap().set(5, 9);
    b.target::<Page>(PON).unwrap().set(0x71, 0x96);
    let mut pon = Controller::new(qpnp::Config { page: p, ..KEYS });
    h.run(pon.start(&mut b, &h)).unwrap();
    let mut r = h.run(pon.reporter(&mut b, &h, Some(PON))).unwrap();
    assert_eq!(r.period(), us(3906));
    b.target::<Page>(p).unwrap().set(0x10, 0x80);
    b.inject(Kind::Gone);
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Err(Error::Gone)
    );
    assert!(!r.pressed().power);
    assert_eq!(
        h.run(r.dispatch(&pon, &mut b, &h, Key::Power)),
        Ok(Report::Press)
    );
    let mut raw = Reporter::new(core::time::Duration::ZERO);
    for _ in 0..2 {
        assert_eq!(
            h.run(raw.dispatch(&pon, &mut b, &h, Key::Resin)),
            Ok(Report::Tap)
        );
    }
}
#[test]
fn send() {
    let mut b =
        qcom_spmi::Controller::new(qcom_spmi_model::windows(&ZeroMmio), qcom_spmi::Config::HOLI);
    let pon = Controller::new(KEYS);
    let f = pon.reporter(&mut b, &NopHal, None);
    hw::testing::assert_send(&f);
    println!("reporter {}", size_of_val(&f));
    drop(f);
    let mut r = Reporter::new(us(125_000));
    let f = r.dispatch(&pon, &mut b, &NopHal, Key::Power);
    hw::testing::assert_send(&f);
    println!("dispatch {}", size_of_val(&f));
    drop(f);
}
proptest! {
    #[test]
    fn interval(raw:u8){
        prop_assert_eq!(u64::from(wire::debounce_us(raw)),2u64.pow(u32::from(raw%16))*1_000_000/16384);
    }
    #[test]
    fn edge_sequence(sequence in prop::collection::vec((any::<bool>(),any::<bool>(),0..=1500u64),0..32)){
        let h=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut b=bus();
        let mut pon=Controller::new(KEYS);
        h.run(pon.start(&mut b,&h)).unwrap();
        let mut r=Reporter::new(us(1000));
        let mut down=[false;2];
        let mut quiet_until=0;
        let mut now=0;
        for (resin,pressed,delay) in sequence{
            now+=delay;
            h.advance(us(delay));
            let n=usize::from(resin);
            let key=if resin{Key::Resin}else{Key::Power};
            b.target::<Page>(PON).unwrap().set(0x10,u8::from(pressed)<<n);
            let actual=h.run(r.dispatch(&pon,&mut b,&h,key)).unwrap();
            let expected=if !resin&&now<quiet_until{Report::Quiet}else{
                if !resin&&!pressed{quiet_until=now+1000;}
                let result=[Report::Tap,Report::Press,Report::Release,Report::Quiet][usize::from(down[n])*2+usize::from(pressed)];
                down[n]=pressed;
                result
            };
            prop_assert_eq!(actual,expected);
            prop_assert_eq!([r.pressed().power,r.pressed().resin],down);
        }
    }
}
