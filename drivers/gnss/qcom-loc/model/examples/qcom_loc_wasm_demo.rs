//! Acquire one synthetic fix without exposing coordinates.
use qcom_loc::{Controller, Coordinates, Event, Fix, State, Timeouts};
use qcom_loc_model::Model;
use qmi::loc::{self, event, fix};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new([0; 100], [0; 200], [0; 200], Timeouts::LINUX).unwrap();
    let mut p = Model::default();
    let register = loc::Registration {
        mask: event::POSITION,
        ..Default::default()
    };
    s.run(c.execute(&mut p, &s, loc::Register, register, &mut |_| {}))
        .unwrap();
    s.run(c.execute(
        &mut p,
        &s,
        loc::SetMode,
        loc::Mode {
            mode: 4,
            interval: None,
        },
        &mut |_| {},
    ))
    .unwrap();
    let start = fix::Criteria {
        session: 1,
        recurrence: Some(loc::SINGLE),
        share: Some(false),
        ..Default::default()
    };
    s.run(c.execute(&mut p, &s, loc::Start, start, &mut |_| {}))
        .unwrap();
    let point = Coordinates::new(12345, -88888).unwrap();
    let (latitude, longitude) = point.bits();
    p.position(fix::Report {
        latitude: Some(latitude),
        longitude: Some(longitude),
        ..Default::default()
    })
    .unwrap();
    let mut matched = false;
    c.step(&mut p, &s, &mut |event| {
        if let Event::Position(r) = event {
            matched = Fix::from_report(r).unwrap().unwrap().coordinates == point;
        }
    })
    .unwrap();
    assert!(matched);
    assert_eq!(c.state(), State::Registered);
    c.stop(&s).unwrap();
    println!("LOC acquired one synthetic fix and released its session");
}
