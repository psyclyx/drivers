//! Dynamic scan controls, noise notifications and one-shot measurements.
use hw::{Bound, time::ms};
use proptest::prelude::*;
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{
    Controller, Error, Event, Fault, Protocol, Setting, State, Timeouts, Wait,
    dynamic::{Field, Report, Scan, Status},
    sensor::{Request, Samples},
};
use syna_tcm_model::{CLIENT, ModelConfig, Panel};
use touch_power_model::clock;

fn world(protocol: Protocol) -> SimSpi {
    let cfg = ModelConfig {
        matrix: [2, 3],
        ..ModelConfig::new(protocol)
    };
    SimSpi::new(TargetBus::default().with(0, Panel::with_config(cfg)))
}
fn panel(bus: &mut SimSpi) -> &mut Panel {
    bus.bus.target(0).unwrap()
}

#[test]
fn status_and_scan() {
    let h = clock();
    let mut c = Controller::new(CLIENT, 5);
    let mut bus = world(Protocol::V2);
    let mut buf = [0; 2048];
    h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
    for (scan, gesture, active) in [
        (Scan::NormalActive, 0, 1),
        (Scan::NormalIdle, 0, 0),
        (Scan::GestureActive, 1, 1),
        (Scan::GestureIdle, 1, 0),
    ] {
        h.run(c.restore(&mut bus, &h, &mut buf, &scan.settings()))
            .unwrap();
        let fields = &panel(&mut bus).parameters;
        assert_eq!(
            (fields[9], fields[1], fields[0xf0]),
            (gesture, active, 1 - active)
        );
    }
    h.run(c.configure(
        &mut bus,
        &h,
        &mut buf,
        Setting::Value(Field::HoldJitter, 0x701),
    ))
    .unwrap();
    assert_eq!(
        h.run(c.parameter(&mut bus, &h, &mut buf, Field::HoldJitter)),
        Ok(0x701)
    );
    panel(&mut bus).queue(0xc2, &[0x11, 0]);
    let result = h.run(c.report(&mut bus, &h, &mut buf)).unwrap();
    assert_eq!(
        result.status().unwrap(),
        Some(Status::MOISTURE | Status::PALM)
    );
    assert_eq!(
        Event::Other(0xc2, &[0]).status(),
        Err(Error::Device(Fault::Report))
    );
    assert_eq!(Event::Idle.status(), Ok(None));
}

#[test]
fn one_shot_and_restore() {
    for protocol in [Protocol::V1, Protocol::V2] {
        let h = clock();
        let mut bus = world(protocol);
        let mut c = Controller::new(CLIENT, 5);
        let mut buf = [0; 2048];
        h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
        let data: Vec<_> = (0..11_u16).flat_map(u16::to_le_bytes).collect();
        for report in [Report::Raw, Report::Delta, Report::Baseline] {
            panel(&mut bus).parameters[1] = 2;
            panel(&mut bus).queue(0xc2, &[1, 0]);
            panel(&mut bus).queue(report as u8, &data);
            let mut mutual = [0; 6];
            let mut channels = [0; 5];
            h.run(c.capture(
                &mut bus,
                &h,
                &mut buf,
                Request {
                    report,
                    timeout: Timeouts::SENSOR,
                },
                Samples {
                    mutual: &mut mutual,
                    channels: &mut channels,
                },
            ))
            .unwrap();
            assert_eq!(mutual, [0, 3, 1, 4, 2, 5]);
            assert_eq!(channels, [9, 10, 6, 7, 8]);
            assert_eq!(panel(&mut bus).parameters[1], 2);
            assert!(!panel(&mut bus).reporting[report as usize]);
        }
    }
}

#[test]
fn timeouts_disable_manual_reports() {
    let h = clock();
    let mut bus = world(Protocol::V2);
    let mut c = Controller::new(CLIENT, 5);
    let mut buf = [0; 2048];
    h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
    let request = Request {
        report: Report::Delta,
        timeout: Bound::new(ms(7), ms(1)),
    };
    let err = h
        .run_within(
            ms(8),
            c.capture(
                &mut bus,
                &h,
                &mut buf,
                request,
                Samples {
                    mutual: &mut [0; 6],
                    channels: &mut [0; 5],
                },
            ),
        )
        .unwrap()
        .unwrap_err();
    assert!(matches!(
        err,
        Error::Timeout {
            waiting_for: Wait::Sensor,
            ..
        }
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(!panel(&mut bus).reporting[0x12]);
    assert_eq!(panel(&mut bus).parameters[1], 0);
}

proptest! {
    #[test]
    fn sensor_bounds(rows in any::<u16>(),cols in any::<u16>(),raw in proptest::collection::vec(any::<u8>(),0..100)){
        let mut mutual=[4;32];let mut channels=[5;32];
        if (Samples{mutual:&mut mutual,channels:&mut channels}).decode(rows,cols,&raw).is_err(){
            prop_assert_eq!(mutual,[4;32]);
            prop_assert_eq!(channels,[5;32]);
        }else{
            prop_assert_eq!(raw.len(),2*(usize::from(rows)*usize::from(cols)+usize::from(rows)+usize::from(cols)));
        }
    }
}
