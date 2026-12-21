//! Analog pack ID measured on an ADC5 sharing the PMIC arbiter.
use adc::Voltage as _;
use proptest::prelude::*;
use qcom_qg::{
    Controller, Error, Fault,
    lut::{BatteryId, Id, Rounding},
};
use qcom_qg_model::{CONFIG, Gauge, PAGE, bus};
use qcom_vadc::{
    Calibration, Channel,
    Generation::{Adc5, Adc7},
    channel::Bias,
};
use qcom_vadc_model::{Page, channel, config};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{PauseAfter, TargetBus};

fn pin() -> Channel {
    Channel {
        calibration: Calibration::Ratiometric,
        id: 0x4b,
        ..channel(Adc5)
    }
}
fn setup() -> (Sim<FlatRegs>, TargetBus, Controller, qcom_vadc::Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = config(Adc5, false);
    let mut b = bus().with(
        cfg.page,
        Page::new(
            qcom_vadc_model::ModelConfig {
                sample: 5000,
                polls: 0,
            },
            Adc5,
            false,
        ),
    );
    let mut c = Controller::new(CONFIG);
    s.run(c.start(&mut b, &s)).unwrap();
    let mut adc = qcom_vadc::Controller::new(cfg);
    s.run(adc.start(&mut b, &s)).unwrap();
    b.log.clear();
    (s, b, c, adc)
}

#[test]
fn age_and_rounding() {
    let (s, mut b, mut c, mut adc) = setup();
    let reading = s
        .run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin()))
        .unwrap()
        .unwrap();
    assert_eq!(reading.microvolts(), 324_394);
    assert_eq!(reading.ohms(), 20_890);
    let ids = [
        Id {
            kohm: &[20],
            age: 0,
        },
        Id {
            kohm: &[21, 28],
            age: 0,
        },
        Id {
            kohm: &[21],
            age: 2,
        },
    ];
    assert_eq!(reading.profile(&ids, 0, None, Rounding::Down), Some(0));
    assert_eq!(reading.profile(&ids, 0, None, Rounding::Nearest), Some(1));
    assert_eq!(
        reading.profile(&ids, 0, Some(2), Rounding::Nearest),
        Some(2)
    );
    assert_eq!(reading.profile(&ids, 101, None, Rounding::Down), None);
    assert_eq!(b.target::<Gauge>(PAGE).unwrap().regs[9], 2);
}

#[test]
fn disconnected_pin_and_adapter() {
    let (s, mut b, mut c, mut adc) = setup();
    for sample in [0, 14, 28_890, 28_900, 0x7fff, 0xffff] {
        b.target::<Page>(config(Adc5, false).page)
            .unwrap()
            .input(sample);
        assert_eq!(
            s.run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin())),
            Ok(None)
        );
    }
    b.target::<Page>(config(Adc5, false).page).unwrap().vanish();
    assert_eq!(
        s.run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin())),
        Err(Error::Gone)
    );
}
#[test]
fn presence_change() {
    struct Swap;
    impl adc::Voltage<TargetBus> for Swap {
        type Error = hw::error::Kind;
        type Channel = bool;
        fn microvolts<H: hw::Sleep + hw::Diag + ?Sized>(
            &mut self,
            b: &mut TargetBus,
            _: &H,
            reinsert: bool,
        ) -> impl Future<Output = Result<u32, Self::Error>> {
            let qg = b.target::<Gauge>(PAGE).unwrap();
            if reinsert {
                qg.regs[9] |= 8;
            } else {
                qg.regs[8] &= !1;
            }
            core::future::ready(Ok(324_394))
        }
    }
    for inserted in [false, true] {
        let (s, mut b, mut c, mut adc) = setup();
        assert_eq!(
            s.run(c.battery_id(&mut b, &s, &mut Swap, inserted)),
            Err(Fault::Missing.into())
        );
        assert_eq!(
            s.run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin())),
            Err(Fault::Missing.into())
        );
        assert_eq!(
            b.target::<Page>(config(Adc5, false).page)
                .unwrap()
                .conversions
                .len(),
            0
        );
        let events = s.run(c.events(&mut b, &s)).unwrap();
        assert_eq!(events.removed(), inserted);
        assert_eq!(events.present(), inserted);
        assert!(events.good_ocv());
    }
}

#[test]
fn reject_ratio_layout() {
    let (s, mut b, _, mut adc) = setup();
    let mut remote = qcom_vadc::Controller::new(config(Adc7, false));
    for (source, input) in [(&mut adc, channel(Adc5)), (&mut remote, pin())] {
        assert_eq!(
            s.run(Bias(source).microvolts(&mut b, &s, input)),
            Err(qcom_vadc::Invalid::Scale.into())
        );
    }
    assert_eq!(b.log.len(), 0);
}
#[test]
fn interrupted_read() {
    let (s, mut b, mut c, mut adc) = setup();
    let expected = s
        .run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin()))
        .unwrap()
        .unwrap();
    let count = b.log.len();
    assert!(count > 4);
    println!("{count} pack ID transfers");
    for at in 1..=count {
        let (s, mut b, mut c, mut adc) = setup();
        let mut paused = PauseAfter::new(&mut b, at);
        {
            let mut source = Bias(&mut adc);
            let mut f = core::pin::pin!(c.battery_id(&mut paused, &s, &mut source, pin()));
            assert!(hw::exec::step(f.as_mut()).is_pending());
        }
        assert_eq!(c.state(), qcom_qg::State::Running);
        // The synchronous ADC fixture is idle after any accepted command.
        s.run(adc.start(&mut b, &s)).unwrap();
        let regs = &mut b.target::<Gauge>(PAGE).unwrap().regs;
        assert_eq!(regs[9], 2);
        regs[9] |= 8;
        assert_eq!(
            s.run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin())),
            Err(Fault::Missing.into())
        );
        assert!(s.run(c.events(&mut b, &s)).unwrap().removed());
        assert_eq!(
            s.run(c.battery_id(&mut b, &s, &mut Bias(&mut adc), pin())),
            Ok(Some(expected))
        );
    }
}
proptest! {
    #[test]
    fn quantized_resistance(mv in 1..1874u32,offset in 0..1000u32){
        let uv=mv*1000+offset;
        let id=BatteryId::from_uv(uv).unwrap();
        prop_assert_eq!(id.microvolts(),uv);
        prop_assert_eq!(id.ohms(),BatteryId::from_uv(mv*1000).unwrap().ohms());
        let d=1_875_000/u64::from(mv)-1000;
        let scaled=u64::from(id.ohms())*d;
        prop_assert!(scaled.abs_diff(100_000_000)*2<=d);
    }
}
