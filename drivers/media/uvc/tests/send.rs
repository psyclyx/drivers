//! The main control futures are `Send` when the caller's types are,
//! checked at compile time over `NopHal`, `HostDma` and a host that does
//! nothing; and their sizes, which the README records.

mod common;

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{BusAddr, NopHal};
use uvc::wire::request::{Query, pu};
use uvc::{Bus, ControlValue, Streaming};
use uvc_model::{ModelConfig, PROCESSING_ID};

use common::null_host::NullHost;
use common::{camera_world, yuyv};

#[test]
fn control_futures_are_send() {
    // A real device and configuration (plain data) from the simulated bus,
    // then everything else swapped for `Send` stand-ins.
    let w = camera_world(ModelConfig::new());
    let dev = w.dev();
    let config = w.config.clone().unwrap();
    let mut cam = w.controller().unwrap();
    let mut s: Streaming = cam.streaming(&config, 0).unwrap();
    let hal = NopHal::new();
    let mut host = NullHost;
    let usb = usb::Config::LINUX;
    let mut alts = [0u8; 32];
    let mut scratch = HostDma::new([0u8; 64], BusAddr(0x1000));
    let mut bus = Bus {
        host: &mut host,
        hal: &hal,
        usb: &usb,
        dev: &dev,
        config: &config,
        alts: &mut alts,
        scratch: &mut scratch,
    };
    let init_controls = {
        let f = cam.init_controls(&mut bus);
        assert_send(&f);
        size_of_val(&f)
    };
    let video_init = {
        let f = cam.video_init(&mut bus, &mut s);
        assert_send(&f);
        size_of_val(&f)
    };
    let set_format = {
        let f = cam.set_format(&mut bus, &mut s, yuyv(640, 480));
        assert_send(&f);
        size_of_val(&f)
    };
    let start = {
        let f = cam.start(&mut bus, &mut s);
        assert_send(&f);
        size_of_val(&f)
    };
    let get = {
        let f = cam.get(&mut bus, PROCESSING_ID, pu::BRIGHTNESS, Query::GetCur);
        assert_send(&f);
        size_of_val(&f)
    };
    let set = {
        let v = ControlValue::from_le(1, 2);
        let f = cam.set(&mut bus, PROCESSING_ID, pu::BRIGHTNESS, &v);
        assert_send(&f);
        size_of_val(&f)
    };
    std::println!(
        "value sizes: Controller {}, Streaming {}",
        size_of::<uvc::Controller>(),
        size_of::<Streaming>()
    );
    std::println!(
        "future sizes: init_controls {init_controls}, video_init {video_init}, set_format {set_format}, start {start}, get {get}, set {set}"
    );
    assert!(
        init_controls > 0 && video_init > 0 && set_format > 0 && start > 0 && get > 0 && set > 0
    );
}
