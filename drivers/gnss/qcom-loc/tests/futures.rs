//! Future size and Send checks.
mod common;
use common::{ignore, pair, session};
use hw::NopHal;
use qcom_loc::{Assistance, Upload};
use qmi::loc;
#[test]
fn send_and_size() {
    let (_, mut c, mut p) = pair();
    let mut events = ignore;
    {
        let f = c.wait(&mut p, &NopHal, common::LIMITS.exchange, &mut events);
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
    let file = Upload::new(
        Assistance::Orbits,
        &[1; 2048],
        Some(0),
        p.peer.service.limits,
    )
    .unwrap();
    {
        let f = c.execute(&mut p, &NopHal, loc::Start, session(), &mut events);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut p, &NopHal, loc::GetMode, &mut events);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = c.upload(&mut p, &NopHal, file, &mut events);
        hw::testing::assert_send(&f);
        println!("upload {}", size_of_val(&f));
    }
}
