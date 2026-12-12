//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `ZeroConfig`, `HostDma` and `NopHal` (never polled). Also
//! prints their sizes for the README.

mod common;

use common::*;
use hw::dma::HostDma;
use hw::testing::{ZeroConfig, ZeroMmio, assert_send};
use hw::{BusAddr, NopHal};
use rtw89::chip::{RxCh, TxCh};
use rtw89::ctrl::Controller;
use rtw89::wire::h2c::RegMsg;
use rtw89::{FwCmdRing, RxRing, TxRing};
use rtw89_model::ModelConfig;

#[test]
fn control_futures_are_send() {
    // The futures' types (and sizes) do not depend on the chip row.
    let config = config_for(&ModelConfig::rtl8922a());
    let chip = config.chip;
    let p = chip.pci;
    let hal = NopHal::new();
    let mut ctrl: Controller<ZeroMmio> = Controller::new(ZeroMmio, config).unwrap();
    let mut fwcmd = FwCmdRing::new(
        ZeroMmio,
        &p.dma.tx[12],
        chip.fwcmd,
        HostDma::new([0u8; 4096], BusAddr(0x1000)),
        HostDma::new([0u8; 4096], BusAddr(0x2000)),
        2,
    )
    .unwrap();
    let mut rxq = RxRing::new(
        ZeroMmio,
        RxCh::Rxq,
        &p.dma.rx[0],
        &p.rings,
        chip.rxd,
        false,
        HostDma::new([0u8; 4096], BusAddr(0x4000)),
        HostDma::new([0u8; 4096], BusAddr(0x5000)),
        2,
        128,
        10,
    )
    .unwrap();
    let ach0: TxRing<_, _, 4> = TxRing::new(
        ZeroMmio,
        TxCh::Ach0,
        &p.dma.tx[0],
        &p.rings,
        HostDma::new([0u8; 4096], BusAddr(0x6000)),
        HostDma::new([0u8; 4096], BusAddr(0x7000)),
        2,
    )
    .unwrap();
    let plans = [fwcmd.plan(), rxq.plan(), ach0.plan()];
    let fw = [0u8; 64];
    let msg = RegMsg::h2c(0, 2, [0; 4]);
    let pci = ZeroConfig;
    let sizes = [
        ("power_on", {
            let f = ctrl.power_on(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("prepare", {
            let f = ctrl.prepare(&hal, &plans);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("download_firmware", {
            let f = ctrl.download_firmware(&hal, &mut fwcmd, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("start", {
            let f = ctrl.start(&hal, &pci);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("bring_up", {
            let f = ctrl.bring_up(&hal, &pci, &plans, &mut fwcmd, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop", {
            let f = ctrl.stop(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("h2c_command", {
            let f = ctrl.h2c_command(&hal, &mut fwcmd, &mut rxq, 1, 8, 1, &[0; 4], |_, _| {});
            assert_send(&f);
            size_of_val(&f)
        }),
        ("msg_reg", {
            let f = ctrl.msg_reg(&hal, &msg, true);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("fw_error", {
            let f = ctrl.fw_error(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("ser_handle", {
            let f = ctrl.ser_handle(&hal, 0x1000, |_| {});
            assert_send(&f);
            size_of_val(&f)
        }),
        ("ser_tick", {
            let f = ctrl.ser_tick(&hal, |_| {});
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 4096, "{name} future is {size} bytes");
    }
    eprintln!("Controller<ZeroMmio>: {} bytes", size_of_val(&ctrl));
    eprintln!("TxRing<_, _, 4>: {} bytes", size_of_val(&ach0));
}
