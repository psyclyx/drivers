//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `HostDma` and `NopHal` (never polled). Also prints their
//! sizes for the README.

mod common;

use common::*;
use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal, Segment};
use mhi::Channel;
use mhi::host::{CMD_ELEMENTS, CtxLayout, Host};
use mhi::image::{Bhie, Image};
use mhi::ring::ring_bytes;

type Buf = HostDma<Vec<u8>>;

fn buf(len: usize, at: u64) -> Buf {
    HostDma::new(vec![0; len], BusAddr(at))
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let ctx = buf(CtxLayout::of(&CONTROLLER).len, 0x10_0000);
    let cmd = buf(ring_bytes(CMD_ELEMENTS), 0x20_0000);
    let ers = [buf(512, 0x30_0000), buf(512, 0x40_0000)];
    let mut host: Host<ZeroMmio, Buf, 2> = Host::new(ZeroMmio, ctx, cmd, ers, config()).unwrap();
    let mut ch: Channel<Buf> = Channel::new(buf(128, 0x50_0000), &CHANNELS[0]).unwrap();
    let segs = [Segment::new(BusAddr(0x60_0000), 256)];
    let mut vector = buf(16, 0x70_0000);
    let mut img = Image {
        sbl: Some(Segment::new(BusAddr(0x80_0000), 512)),
        amss: Some(Bhie {
            segments: &segs,
            vector: &mut vector,
        }),
    };
    let sizes = [
        ("power_up", {
            let f = host.power_up(&hal, &mut img);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("recover", {
            let f = host.recover(&hal, &mut img);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("start_channel", {
            let f = host.start_channel(&hal, &mut ch);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop_channel", {
            let f = host.stop_channel(&hal, &mut ch);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("reset_channel", {
            let f = host.reset_channel(&hal, &mut ch);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("rddm_download", {
            let f = host.rddm_download(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("force_rddm", {
            let f = host.force_rddm(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("power_down", {
            let f = host.power_down(&hal, true);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 2048, "{name} future is {size} bytes");
    }
    eprintln!("Host<_, _, 2>: {} bytes", size_of_val(&host));
}
