//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `HostDma` and `NopHal` (never polled). Also prints their
//! sizes for the README.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

use ath11k::ctrl::{Config, Controller};
use ath11k::htc::Htc;
use ath11k::link::Link;
use ath11k::quirks::{HwRev, chip, device};
use ath11k::{FwFiles, FwMem, QmiLink, Rx};
use hw::dma::HostDma;
use hw::pci::{PciId, PciKey, vendor};
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal};
use mhi::image::Image;

type D = HostDma<Vec<u8>>;

fn dma(n: usize) -> D {
    HostDma::new(vec![0u8; n], BusAddr(0x10_0000))
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let cfg = Config::for_pci(PciKey::new(PciId::new(vendor::QCOM, device::QCA6390))).unwrap();
    let mut ctrl: Controller<ZeroMmio, D, 2> = Controller::new(
        ZeroMmio,
        dma(1 << 16),
        dma(4096),
        [dma(4096), dma(8192)],
        cfg,
    )
    .unwrap();
    let t = cfg.mhi.controller;
    let mut q = QmiLink::new(t, dma(4096), dma(4096), dma(1 << 20), dma(1 << 20), 8192, 1).unwrap();
    let mut mem = FwMem::new([dma(1 << 16)]);
    let m3 = dma(64);
    let mut files = FwFiles {
        board2: None,
        board: None,
        regdb: None,
        caldata: None,
        qdss: None,
        variant: "",
        m3: Some((&m3, 64)),
        mem: &mut mem,
        pmu: None,
    };
    let mut l: Link<D> = Link::new(Htc::new(chip(HwRev::Qca6390Hw20), 1).unwrap());
    let mut buf = [0u8; 64];
    let mut ignore = |_: Rx, _: &[u8]| {};
    let mut img: Image<'_, D> = Image {
        sbl: None,
        amss: None,
    };
    let sizes = [
        ("power_up", {
            let f = ctrl.power_up(&hal, &mut img);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("power_down", {
            let f = ctrl.power_down(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("qmi_bring_up", {
            let f = ctrl.qmi_bring_up(&hal, &mut q, &mut files, &mut buf);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("htc_bring_up", {
            let f = ctrl.htc_bring_up(&hal, &mut l, &mut buf);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("wmi_init", {
            let f = ctrl.wmi_init(&hal, &mut l, 1, &[], &mut buf, &mut ignore);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("collect_dump", {
            let mut v = dma(16);
            let f = ctrl.collect_dump(&hal, &[], &mut v);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 16384, "{name} future is {size} bytes");
    }
    eprintln!("Controller<_, _, 2>: {} bytes", size_of_val(&ctrl));
}
