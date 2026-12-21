//! BCL data freshness, per-instance conversion and recovery.
use hw::{NopHal, hal::block_on};
use proptest::prelude::*;
use qcom_bcl::{
    Config, Controller, CurrentTrip, Error, Fault, Invalid, Limits, Range, Reading, Scale, State,
    VoltageTrips,
    regs::{BCL_IBAT_HIGH, BCL_MONITOR_EN, BCL_VBAT_READ},
};
use qcom_bcl_model::{CONFIG, Injection, LIMITS, Model, ModelConfig, PAGE, bus};
use spmi_model::TargetBus;

fn run<T>(f: impl core::future::Future<Output = T>) -> T {
    block_on(f, || {})
}
#[test]
fn levels_cache_and_voltage() {
    let hal = NopHal::new();
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    run(PAGE.write(&mut b, &hal, spmi::irq::SET_TYPE, &[7, 7, 0])).unwrap();
    run(PAGE.write(&mut b, &hal, spmi::irq::EN_SET, &[7])).unwrap();
    let detected = run(c.start(&mut b, &hal)).unwrap();
    assert!(detected.voltage && !detected.enabled);
    assert_eq!(b.pending(PAGE), 3);
    let trips = run(c.voltage_trips(&mut b, &hal)).unwrap().unwrap();
    assert_eq!(
        trips,
        VoltageTrips {
            adc: 3388,
            low: 3100,
            severe: 2925
        }
    );
    let initial = run(c.on_irq(&mut b, &hal, 6)).unwrap();
    assert_eq!(initial.pending, 2);
    assert_eq!(initial.sample.current_ma, Reading::Fresh(1875));
    assert_eq!(initial.sample.voltage_mv, Reading::Fresh(3836));
    b.target::<Model>(PAGE).unwrap().conversion(0, 127, 0);
    let event = run(c.on_irq(&mut b, &hal, 7)).unwrap();
    assert_eq!(event.pending, 0);
    assert_eq!(event.sample.current_ma, Reading::Cached(1875));
    assert_eq!(event.sample.voltage_mv, Reading::Cached(3836));
    b.target::<Model>(PAGE).unwrap().conversion(-24, 76, 3);
    assert_eq!(
        run(c.sample(&mut b, &hal)).unwrap().current_ma,
        Reading::Fresh(-1875)
    );
    run(c.stop(&mut b, &hal)).unwrap();
    assert_eq!(b.pending(PAGE), 3);
    run(PAGE.write(&mut b, &hal, spmi::irq::LATCHED_CLR, &[3])).unwrap();
    assert_eq!(b.pending(PAGE), 0);
    assert_eq!(b.target::<Model>(PAGE).unwrap().reg(BCL_MONITOR_EN), 5);
}
#[test]
fn missing_values_and_disabled_adc() {
    let hal = NopHal::new();
    let mut m = Model::new(ModelConfig {
        voltage: false,
        ..ModelConfig::default()
    });
    m.conversion(0, 75, 3);
    m.inject(Injection::Fail(BCL_VBAT_READ));
    let mut b = TargetBus::default().with(PAGE, m);
    let mut c = Controller::new(CONFIG);
    run(c.start(&mut b, &hal)).unwrap();
    assert_eq!(run(c.voltage_trips(&mut b, &hal)), Ok(None));
    let reading = run(c.sample(&mut b, &hal)).unwrap();
    assert_eq!(reading.current_ma, Reading::Unavailable);
    assert_eq!(reading.voltage_mv, Reading::Unavailable);
}
#[test]
fn failed_sample_does_not_advance_cache() {
    let hal = NopHal::new();
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    run(c.start(&mut b, &hal)).unwrap();
    let normal = run(c.sample(&mut b, &hal)).unwrap();
    let m = b.target::<Model>(PAGE).unwrap();
    m.conversion(1, 22, 3);
    m.inject(Injection::Fail(BCL_VBAT_READ));
    assert_eq!(
        run(c.sample(&mut b, &hal)),
        Err(Error::Device(Fault::Bus(hw::Kind::Device)))
    );
    b.target::<Model>(PAGE).unwrap().conversion(0, 127, 0);
    let reading = run(c.sample(&mut b, &hal)).unwrap();
    assert_eq!(reading.current_ma.value(), normal.current_ma.value());
    assert_eq!(reading.voltage_mv.value(), normal.voltage_mv.value());
}
#[test]
fn limit_update_and_recovery() {
    let hal = NopHal::new();
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    let boot = run(c.start(&mut b, &hal)).unwrap();
    run(c.set_limits(&mut b, &hal, LIMITS)).unwrap();
    assert_eq!(c.thresholds(), [76, 104]);
    let n = b.log.len();
    run(c.set_limits(&mut b, &hal, LIMITS)).unwrap();
    assert_eq!(b.log.len(), n);
    b.target::<Model>(PAGE)
        .unwrap()
        .inject(Injection::Ignore(BCL_IBAT_HIGH));
    assert_eq!(
        run(c.set_limits(&mut b, &hal, Limits::default())),
        Err(Error::Device(Fault::Threshold))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.thresholds(), [76, 104]);
    run(c.restore(&mut b, &hal)).unwrap();
    run(c.stop(&mut b, &hal)).unwrap();
    assert_eq!(c.thresholds(), boot.thresholds);
    b.inject(hw::Kind::Gone);
    assert_eq!(run(c.start(&mut b, &hal)), Err(Error::Gone));
}
#[test]
fn scales() {
    let normal = Scale::PMIC5;
    let ccm = Scale {
        ccm: true,
        ..normal
    };
    assert_eq!(normal.current(0x80), -10_000);
    assert_eq!(normal.current(0xff), -78);
    assert_eq!(Scale { qg: true, ..normal }.current(2), 781);
    assert_eq!(
        Scale {
            range: Range::Extended,
            ..normal
        }
        .current(2),
        390
    );
    assert_eq!(
        Scale {
            unshifted: true,
            ..normal
        }
        .encode(CurrentTrip::High, 3000),
        Ok(38)
    );
    assert_eq!(ccm.encode(CurrentTrip::Severe, 1800), Ok(10));
    assert_eq!(ccm.encode(CurrentTrip::Severe, 3000), Ok(14));
    assert!(ccm.encode(CurrentTrip::Severe, 799).is_err());
    assert!(normal.encode(CurrentTrip::High, u32::MAX).is_err());
    assert_eq!(normal.voltage_trips([10, 75, 99]).low, 3600);
    let invalid = Limits {
        high: Some(4000),
        severe: None,
    };
    assert_eq!(
        normal.limits([70, 99], invalid),
        Err(Error::Invalid(Invalid::Order))
    );
    assert_eq!(Range::from_cell(&[2, 0, 0, 0]), Ok(Range::Extended));
    for cell in [&[][..], &[0, 1], &[3], &[1, 0, 0, 0, 0]] {
        assert!(Range::from_cell(cell).is_err());
    }
}
#[test]
fn per_instance() {
    let hal = NopHal::new();
    let mut b = bus();
    let other = spmi::Peripheral::new(4, 0x3d).unwrap();
    b.attach(other, Model::default());
    let mut c = Controller::new(CONFIG);
    let mut detected = Controller::new(Config {
        page: other,
        scale: Scale {
            range: Range::Double,
            ..Scale::PMIC5
        },
    });
    run(c.start(&mut b, &hal)).unwrap();
    run(detected.start(&mut b, &hal)).unwrap();
    assert_eq!(
        run(detected.sample(&mut b, &hal)).unwrap().current_ma,
        Reading::Fresh(3750)
    );
    assert_eq!(
        run(c.sample(&mut b, &hal)).unwrap().current_ma,
        Reading::Fresh(1875)
    );
}
#[test]
fn send() {
    let hal = NopHal::new();
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let mut c = Controller::new(CONFIG);
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.sample(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("sample {}", size_of_val(&f));
    }
    {
        let f = c.set_limits(&mut b, &hal, LIMITS);
        hw::testing::assert_send(&f);
        println!("limits {}", size_of_val(&f));
    }
    {
        let f = c.set_limit(&mut b, &hal, CurrentTrip::High, Some(3000));
        hw::testing::assert_send(&f);
        println!("limit {}", size_of_val(&f));
    }
    {
        let f = c.measure(&mut b, &hal, qcom_bcl::Input::Alarm(qcom_bcl::Level::L1));
        hw::testing::assert_send(&f);
        println!("measure {}", size_of_val(&f));
    }
    {
        let f = c.on_irq(&mut b, &hal, 7);
        hw::testing::assert_send(&f);
        println!("event {}", size_of_val(&f));
    }
    {
        let f = c.restore(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn calibrated(raw:u8,ccm:bool,qg:bool,unshifted:bool,ma in 0..100_000u32){
    let scale=Scale{ccm,qg,unshifted,..Scale::PMIC5};
    let factor=if ccm{15_625_i64}else{78_127};
    let actual=i64::from(raw.cast_signed())*factor*10/if qg{2000}else{10_000};
    prop_assert_eq!(i64::from(scale.current(raw)),actual);
    if let Ok(code)=scale.encode(CurrentTrip::High,ma){prop_assert!(scale.threshold(CurrentTrip::High,code)<=ma);}
 }
}
