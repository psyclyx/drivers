//! Reserve and activate one synthetic partition.
use gs_slc::{Controller, Granule};
use gs_slc_model::{CONFIG, Plugin};
use hw::{NopHal, hal::block_on};
fn main() {
    let mut p = Plugin::default();
    let mut c = Controller::new(Granule::Kib8);
    let h = NopHal;
    block_on(
        async {
            c.start(&mut p, &h).await.unwrap();
            let key = c.allocate(&mut p, &h, CONFIG).await.unwrap();
            c.enable(&mut p, &h, key).await.unwrap();
            let event = c.check(&mut p, &h).await.unwrap().unwrap();
            assert_eq!(event.bytes, 262_144);
            println!("Partition {} has {} bytes", key.id(), event.bytes);
            c.free(&mut p, &h, key).await.unwrap();
            c.stop(&h).unwrap();
        },
        || panic!("unexpected wait"),
    );
}
