//! Simulated cooling vote, alarms and release.
#![forbid(unsafe_code)]
use hw::time::ms;
use sim::{DMA_BASE, FlatRegs, Sim};
use usbc_cooling::{Controller, Handoff, State, Trip};
use usbc_cooling_model::{Port, Sensor, TEST};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Port::default();
    let mut c = Controller::new(TEST).unwrap();
    c.start(&h, Handoff::Open(true)).unwrap();
    let trip = Trip::new(60_000, 45_000).unwrap();
    let mut sensor = Sensor(Some(61_000));
    h.advance(ms(100));
    for _ in 0..10 {
        let vote = trip.read(&sensor, 0, c.demand());
        let change = h.run(c.step(&mut (), &h, &mut port, vote)).unwrap();
        if let Some(stats) = change.resumed {
            println!(
                "connected {:?}, throttled {:?}, unplug qualified after {:?}",
                stats.to_trip.unwrap(),
                stats.throttled,
                stats.clearing
            );
            break;
        }
        h.advance(change.next.map_or(ms(200), |t| t.since(h.now())));
        sensor.0 = Some(43_000);
    }
    assert_eq!(c.state(), State::Open);
    h.run(c.stop(&mut (), &h, &mut port)).unwrap();
}
