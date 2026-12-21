//! Send trait and wait size with a leased packet transport.
mod common;
use common::{fast, world};
use hw::NopHal;
use qcom_apr_model::Model;
#[test]
fn movable_wait() {
    world(|c| {
        let mut m = Model::default();
        c.start(&NopHal).unwrap();
        let port = c.port(&NopHal, &mut m, 1).unwrap();
        hw::testing::assert_send(&port);
        let f = c.wait(&NopHal, &mut m, fast());
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    });
}
