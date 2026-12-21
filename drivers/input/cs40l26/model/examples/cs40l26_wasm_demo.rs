//! HALO download, I²C effect playback, completion and hibernate.
use cirrus_dsp::{Algorithm, Firmware};
use cs40l26::{Boot, Controller, Effect, I2cPort, Image, Sine, State};
use cs40l26_model::{CLIENT, bus, config, image};
use hw::{Bound, time::ms};
fn main() {
    let mut adapter = bus();
    let mut frame = [0; 68];
    let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let bytes = image::firmware(image::ROOT);
    let mut algorithms = [Algorithm::EMPTY; 16];
    let mut workspace = [0; 512];
    let mut c = Controller::new(config()).unwrap();
    let id = s.run(c.start(&mut io, &s)).unwrap();
    let fw = Image {
        boot: Boot::Patch,
        firmware: Firmware::parse(&bytes).unwrap(),
        tuning: &[],
    };
    s.run(c.boot(&mut io, &s, fw, &mut algorithms, &mut workspace))
        .unwrap();
    let wave = s
        .run(c.sine(
            &mut io,
            &s,
            1,
            Sine {
                period_ms: 6,
                level: 36,
                duration_ms: 90,
            },
        ))
        .unwrap();
    s.run(c.play(
        &mut io,
        &s,
        Effect {
            wave,
            duration_ms: 90,
            inverted: false,
        },
    ))
    .unwrap();
    s.run(c.stop(&mut io, &s)).unwrap();
    s.run(c.wait(&mut io, &s, Bound::new(ms(100), ms(1)), |e| {
        println!("event {e:?}");
    }))
    .unwrap();
    assert_eq!(c.state(), State::Ready);
    s.run(c.suspend(&mut io, &s)).unwrap();
    s.run(c.resume(&mut io, &s)).unwrap();
    s.run(c.shutdown(&mut io, &s)).unwrap();
    println!("CS40L26 {id:?} haptic and PM cycle complete");
}
