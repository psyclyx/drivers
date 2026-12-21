//! Set a synthetic thermal trip then service an interrupt.
use gs_tmu::{Controller, Trip};
use gs_tmu_model::Plugin;
use hw::{NopHal, hal::block_on};
fn main() {
    let mut fw = Plugin::new(1);
    let mut driver = Controller::new(1).unwrap();
    let h = NopHal;
    let mut trips = [None; 8];
    trips[2] = Some(Trip {
        threshold: 72,
        hysteresis: 4,
        interrupt: true,
    });
    block_on(
        async {
            driver.start(&mut fw, &h).await.unwrap();
            {
                let mut zone = driver.zone(&mut fw, &h, 0).unwrap();
                zone.configure(&trips).await.unwrap();
                zone.enable(true).await.unwrap();
            }
            fw.sensors[0].sample(73);
            let mut zone = driver.zone(&mut fw, &h, 0).unwrap();
            let temp = zone.service().await.unwrap();
            assert_eq!(zone.trip_count(2).await.unwrap(), 1);
            println!("TMU {} m°C", temp.millicelsius());
            driver.stop(&mut fw, &h).await.unwrap();
        },
        || panic!("unexpected delay"),
    );
}
