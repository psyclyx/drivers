//! The blocks of the SM8850: no first round bit, peaks and resume.
use hw::{Instant, Mmio, NopHal, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal};
use qcom_tsens::{
    Config, Controller, Error, Fault, Invalid, Peak, Quality, Reader, State, Trips, Unsupported,
    Version,
};
use qcom_tsens_model::{Injection, Model, ModelConfig, ROOT};
use sim::{DMA_BASE, Sim};

/// TSENS 1 has twelve sensors.
fn world() -> Sim<Model> {
    let mut d = Model::new(ModelConfig {
        sensors: 0xfff,
        // It never reports the round.
        ready: None,
        ..ModelConfig::default()
    });
    d.version = 0x3001_0000;
    Sim::new(d, DMA_BASE)
}
const TRIPS: Trips = Trips {
    low: Some(-10_000),
    high: Some(95_000),
};

#[test]
fn a_sample_needs_only_its_valid_bit() {
    let s = world();
    let m = s.mmio();
    let mut c = Controller::new(m.window(ROOT), m.window(0), Config::V2);
    assert_eq!(c.start(&s).unwrap().sensors, 0xfff);
    s.with_device(|d, _| d.temperature(11, -12_300));
    let read = s.run_within(ms(1), c.sample(&s, 11)).unwrap().unwrap();
    assert_eq!((read.milli, read.quality), (-12_300, Quality::Valid));
    assert_eq!(s.now(), Instant::ZERO);
    let r = Reader::new(&m.window(ROOT), m.window(0)).unwrap();
    assert_eq!(r.sample_now(11), Ok(read));
    assert_eq!(r.sample_now(12), Err(Invalid::Sensor(12).into()));
    // The older driver waits for the round and gives up.
    let mut old = Controller::new(m.window(ROOT), m.window(0), Config::V26);
    old.start(&s).unwrap();
    assert!(s.run_within(ms(10), old.sample(&s, 11)).unwrap().is_err());
}
#[test]
fn peaks() {
    let s = world();
    let m = s.mmio();
    let mut c = Controller::new(m.window(ROOT), m.window(0), Config::V2);
    assert_eq!(c.peaks(), Err(Invalid::State.into()));
    c.start(&s).unwrap();
    assert_eq!(c.version(), Ok(Version { major: 3, minor: 1 }));
    assert_eq!(c.peaks(), Ok([None, None]));
    for (id, milli) in [(3, 41_000), (7, -5_500), (2, 88_800), (3, 30_000)] {
        s.with_device(|d, _| d.temperature(id, milli));
    }
    let peak = |sensor, milli| Some(Peak { milli, sensor });
    assert_eq!(c.peaks(), Ok([peak(7, -5_500), peak(2, 88_800)]));
    s.with_device(|d, _| d.version = 0x2009_0000);
    assert_eq!(c.peaks(), Err(Unsupported::Peaks.into()));
}
#[test]
fn trips_come_back_after_a_power_loss() {
    let s = world();
    let m = s.mmio();
    let mut c = Controller::new(m.window(ROOT), m.window(0), Config::V2);
    c.start(&s).unwrap();
    c.set_trips(&s, 5, TRIPS).unwrap();
    let old = c.irq_handle().unwrap();
    s.with_device(|d, _| d.reset());
    s.with_device(|d, _| d.temperature(5, 96_000));
    assert!(!s.irq_asserted());
    s.with_device(|d, _| d.reset());
    let queued = old.take_irq().unwrap();
    c.resume(&s).unwrap();
    assert!(c.on_irq(queued).is_err());
    assert_eq!(c.trips(5), Ok(TRIPS));
    s.with_device(|d, _| d.temperature(5, 96_000));
    assert!(s.irq_asserted());
    // Another set of sensors is another chip state.
    s.with_device(|d, _| d.inject(Injection::Sensors(1)));
    assert_eq!(c.resume(&s), Err(Fault::Layout.into()));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn removal_during_resume() {
    let run = |plan: &Removal| {
        let s = world();
        let m = Faulty::new(s.mmio(), plan);
        let mut c = Controller::new(m.window(ROOT), m.window(0), Config::V2);
        c.start(&s)
            .and_then(|_| c.set_trips(&s, 5, TRIPS))
            .and_then(|()| c.resume(&s))
            .and_then(|()| c.peaks())
    };
    let whole = Removal::after(u64::MAX);
    run(&whole).unwrap();
    for k in 0..=whole.accesses() {
        let cut = Removal::after(k);
        match run(&cut) {
            Ok(_) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn send() {
    let c = Controller::new(ZeroMmio, ZeroMmio, Config::V2);
    let f = c.sample(&NopHal, 0);
    hw::testing::assert_send(&f);
    println!("sample {}", size_of_val(&f));
}
