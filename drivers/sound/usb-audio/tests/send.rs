//! The main control futures are `Send` when the caller's types are
//! (D5.4), checked at compile time over `NopHal`, `HostDma` and a host
//! that does nothing; and their sizes, which the README records.

mod common;

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{ArrayMmio, BusAddr, NopHal};
use usb_audio::{Bus, Controller, Direction, PcmFormats, Request};

use common::null_host::NullHost;
use common::{fast, uac2_world};

type Dma = HostDma<[u8; 256]>;

#[test]
fn control_futures_are_send() {
    // A real device and configuration (plain data) from the simulated bus,
    // then everything else swapped for `Send` stand-ins.
    let w = uac2_world();
    let dev = w.dev();
    let config = w.config.clone().unwrap();
    let mut audio = Controller::attach(&config, &dev, fast(), 0).unwrap();
    let hal = NopHal::<ArrayMmio<4>, Dma>::new();
    let mut host = NullHost;
    let usb = usb::Config::LINUX;
    let mut alts = [0u8; 32];
    let mut scratch = HostDma::new([0u8; 256], BusAddr(0x1000));
    let mut bus = Bus {
        host: &mut host,
        hal: &hal,
        usb: &usb,
        dev: &dev,
        config: &config,
        alts: &mut alts,
        scratch: &mut scratch,
    };
    let req = Request {
        direction: Direction::Playback,
        format: PcmFormats::S32_LE,
        rate: 48000,
        channels: 2,
    };
    let bind = {
        let f = audio.bind(&mut bus);
        assert_send(&f);
        size_of_val(&f)
    };
    let open = {
        let f = audio.open(&mut bus, req);
        assert_send(&f);
        size_of_val(&f)
    };
    let rate = {
        let f = audio.set_sample_rate(&mut bus, 0, 48000);
        assert_send(&f);
        size_of_val(&f)
    };
    let set_interface = {
        let f = audio.set_interface(&mut bus, 1, 0);
        assert_send(&f);
        size_of_val(&f)
    };
    std::println!(
        "future sizes: bind {bind}, open {open}, set_sample_rate {rate}, set_interface {set_interface}"
    );
    assert!(bind > 0 && open > 0 && rate > 0 && set_interface > 0);
}
