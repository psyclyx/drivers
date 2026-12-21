//! Build-time Send contracts and task sizing.
mod common;
use common::{APP, GRAPH, VOIP, cfg, sink};
use hw::{BusAddr, NopHal, dma::HostDma};
use q6::voice::Command;
use q6voice::{Controller, Options, Role, Window};
#[test]
fn movable_waits() {
    let mut scratch = [0; 768];
    let mut desc = HostDma::new([0; 8192], BusAddr(0x4000));
    let mut windows =
        [Window::new(HostDma::new([0; 8192], BusAddr(0x8000)), Role::Exchange).unwrap()];
    let mut c = Controller::new(
        APP,
        VOIP,
        cfg(),
        &mut scratch,
        Some(&mut desc),
        &mut windows,
    )
    .unwrap();
    let mut port = ipc_model::Queue::new(4, 768);
    let mut b = c.bind(&mut port, sink);
    let h = &NopHal;
    hw::testing::assert_send(&b);
    {
        let f = b.start(h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = b.open(h);
        hw::testing::assert_send(&f);
        println!("open {}", size_of_val(&f));
    }
    {
        let f = b.map(h, 0);
        hw::testing::assert_send(&f);
        println!("map {}", size_of_val(&f));
    }
    {
        let f = b.shared(h, 0);
        hw::testing::assert_send(&f);
        println!("shared {}", size_of_val(&f));
    }
    {
        let f = b.graph(h, GRAPH);
        hw::testing::assert_send(&f);
        println!("graph {}", size_of_val(&f));
    }
    {
        let f = b.calibrate(h, &[]);
        hw::testing::assert_send(&f);
        println!("calibrate {}", size_of_val(&f));
    }
    {
        let f = b.run(h, Options::LINUX);
        hw::testing::assert_send(&f);
        println!("run {}", size_of_val(&f));
    }
    {
        let f = b.pause_device(h);
        hw::testing::assert_send(&f);
        println!("pause_device {}", size_of_val(&f));
    }
    {
        let f = b.execute(h, Command::GetFocus);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = b.finish(h);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = b.stop(h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
