//! Send contracts and task sizes for representative operations.
mod common;
use common::{OPEN, S, cfg, model, sink};
use hw::{BusAddr, NopHal, dma::HostDma};
use q6listen::{Controller, Input, Lab, Role, Slot, Window};
#[test]
fn movable_waits() {
    let mut scratch = [0; 512];
    let mut windows = [Window::new(HostDma::new([0; 4096], BusAddr(0x4000)), Role::Sound).unwrap()];
    let mut slots = [Slot::new(); 4];
    let mut c = Controller::new(cfg(), &mut windows, &mut slots, &mut scratch).unwrap();
    let mut port = ipc_model::Queue::new(8, 512);
    let mut client = c.bind(&mut port, sink);
    let h = &NopHal;
    hw::testing::assert_send(&client);
    {
        let f = client.finish(h);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = client.execute(h, S, OPEN);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = client.connect(h, S, Input::port(1));
        hw::testing::assert_send(&f);
        println!("connect {}", size_of_val(&f));
    }
    {
        let f = client.load(h, S, 0, model(0, 0), &[5; 64]);
        hw::testing::assert_send(&f);
        println!("load {}", size_of_val(&f));
    }
    {
        let f = client.lookahead(h, S, Lab::LINUX);
        hw::testing::assert_send(&f);
        println!("lookahead {}", size_of_val(&f));
    }
    {
        let f = client.shutdown(h, S);
        hw::testing::assert_send(&f);
        println!("shutdown {}", size_of_val(&f));
    }
}
