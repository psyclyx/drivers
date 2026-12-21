//! Movable futures with independent packet storage.
mod common;
use common::{ignore, pair};
use hw::NopHal;
use qmi::wds;

#[test]
fn send_futures() {
    let (mut c, mut peer) = pair();
    let mut events = ignore;
    {
        let f = c.configure(&mut peer, &NopHal, &mut events);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.activate(
            &mut peer,
            &NopHal,
            wds::StartSettings::default(),
            &mut events,
        );
        hw::testing::assert_send(&f);
        println!("activate {}", size_of_val(&f));
    }
    {
        let f = c.refresh(&mut peer, &NopHal, &mut events);
        hw::testing::assert_send(&f);
        println!("refresh {}", size_of_val(&f));
    }
    {
        let f = c.deactivate(&mut peer, &NopHal, None, &mut events);
        hw::testing::assert_send(&f);
        println!("deactivate {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut peer, &NopHal, wds::GetSettings, &mut events);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
}
