//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `ZeroConfig`, `HostDma` and `NopHal` (never polled). Also
//! prints their sizes for the README.

mod common;

use hw::NopHal;
use hw::dma::HostDma;
use hw::testing::{ZeroConfig, ZeroMmio, assert_send};
use sof::wire::ipc4::Header;
use sof::{CodeLoader, Config, Controller, Image, ImageKind, Ipc4Image, Request};
use sof_model::{ModelConfig, firmware_file, library_file, payload};

#[test]
fn control_futures_are_send() {
    let cfg = ModelConfig::tgl_ipc4();
    let config: Config = common::config_for(&cfg);
    let file = firmware_file(&cfg, &payload(0x1000));
    let img = Image::parse(&file, ImageKind::Ipc4, config.board.chip.man4_fw_hdr_offset).unwrap();
    let lib_file = library_file(&cfg, 0x1000);
    let lib = Ipc4Image::parse(&lib_file, config.board.chip.man4_fw_hdr_offset, 1).unwrap();
    let hal = NopHal::new();
    let pci = ZeroConfig;
    let mk = |n| HostDma::new(vec![0u8; n], hw::BusAddr(0x1000));
    let mut loader = CodeLoader::new(mk(4096), mk(0x2000))
        .unwrap()
        .with_iccmax(mk(4096), mk(4096))
        .unwrap();
    let mut ctrl: Controller<ZeroMmio> = Controller::new(ZeroMmio, ZeroMmio, config);
    let mut reply = [0u8; 16];
    let mut deliver = sof::ignore_inbound;
    let req = Request::Ipc4 {
        header: Header::set_d0ix(0),
        payload: &[],
    };
    let sizes = [
        ("probe", {
            let f = ctrl.probe(&hal, &pci);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("boot", {
            let f = ctrl.boot(&hal, &pci, &mut loader, &img);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("boot_imr", {
            let f = ctrl.boot_imr(&hal, &pci);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("ipc", {
            let f = ctrl.ipc(&hal, req, &mut reply, &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("set_d0i3", {
            let f = ctrl.set_d0i3(&hal, true);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("power_down", {
            let f = ctrl.power_down(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("load_library", {
            let f = ctrl.load_library(&hal, &mut loader, &lib);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 4096, "{name} future is {size} bytes");
    }
    eprintln!("Controller<ZeroMmio>: {} bytes", size_of_val(&ctrl));
}

#[test]
fn skylake_boot_is_send() {
    let cfg = ModelConfig::skl();
    let config: Config = common::config_for(&cfg);
    let file = firmware_file(&cfg, &payload(0x1000));
    let img = Image::parse(&file, ImageKind::Ipc4, config.board.chip.man4_fw_hdr_offset).unwrap();
    let hal = NopHal::new();
    let pci = ZeroConfig;
    let mk = |n| HostDma::new(vec![0u8; n], hw::BusAddr(0x1000));
    let mut loader = CodeLoader::new(mk(4096), mk(0x2000)).unwrap();
    let mut ctrl: Controller<ZeroMmio> = Controller::new(ZeroMmio, ZeroMmio, config);
    let f = ctrl.boot(&hal, &pci, &mut loader, &img);
    assert_send(&f);
    eprintln!("boot (skl): {} bytes", size_of_val(&f));
}
