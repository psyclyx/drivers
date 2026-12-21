//! Report one aggregate touch sequence through a synthetic GPIO provider.
use hw::NopHal;
use qbt::{Area, Controller, Policy};
use qbt_model::Model;
fn main() {
    let mut gpio = Model::default();
    let mut client = Controller::new(gpio.config().wiring());
    client.start(&mut gpio, &NopHal).unwrap();
    client
        .configure(Policy {
            area: Area {
                left: 10,
                right: 40,
                top: 20,
                bottom: 80,
            },
            events: true,
            intr2: true,
            ..Policy::DISABLED
        })
        .unwrap();
    for frame in [
        Model::frame(&[(1, 14, 27)]),
        Model::frame(&[(1, 38, 73)]),
        Model::frame(&[]),
    ] {
        client
            .touch(&mut gpio, &NopHal, &frame, |e| {
                println!("{:?} {:?}", e.phase, e.point);
            })
            .unwrap();
    }
    client.stop(&mut gpio, &NopHal, |_| panic!()).unwrap();
    assert_eq!(gpio.writes, [false, true, false]);
}
