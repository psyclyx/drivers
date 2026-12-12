//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `ZeroConfig`, `HostDma` and `NopHal` (never polled). Also
//! prints their sizes for the README.

mod common;

use common::*;
use hw::dma::HostDma;
use hw::testing::{ZeroConfig, ZeroMmio, assert_send};
use hw::{BusAddr, NopHal};
use rtw88::ctrl::{C2hWait, Controller};
use rtw88::queue::TxQueue;
use rtw88::{RsvdPage, RxRing, TxRing};
use rtw88_model::ModelConfig;

fn dma(at: u64) -> HostDma<[u8; 8192]> {
    HostDma::new([0u8; 8192], BusAddr(at))
}

#[test]
fn control_futures_are_send() {
    let config = config_for(&ModelConfig::rtl8822b());
    let hal = NopHal::new();
    let mut ctrl: Controller<ZeroMmio> = Controller::new(ZeroMmio, config).unwrap();
    let mut rsvd = RsvdPage::new(dma(0x1000), dma(0x4000), 48).unwrap();
    let mut h2cq: TxRing<_, _> = TxRing::new(
        ZeroMmio,
        TxQueue::H2c,
        48,
        dma(0x10000),
        dma(0x20000),
        4,
        80,
    )
    .unwrap();
    let mut rxq = RxRing::new(ZeroMmio, dma(0x30000), dma(0x40000), 2, 1024).unwrap();
    let plans = [rsvd.plan(), h2cq.plan(), rxq.plan()];
    let fw = [0u8; 64];
    let mut phy = [0u8; 1024];
    let mut log = [0u8; 1024];
    let pci = ZeroConfig;
    let cmd = [0u8; 8];
    let sizes = [
        ("probe", {
            let f = ctrl.probe(&hal, &plans, &mut rsvd, &fw, &mut phy, &mut log);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("init_pci", {
            let f = ctrl.init_pci(&hal, &pci);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("power_on", {
            let f = ctrl.power_on(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("download_firmware", {
            let f = ctrl.download_firmware(&hal, &mut rsvd, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("init_trx", {
            let f = ctrl.init_trx(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("bring_up", {
            let f = ctrl.bring_up(&hal, &plans, &mut rsvd, &mut h2cq, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop", {
            let f = ctrl.stop(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("write_rsvd_page", {
            let f = ctrl.write_rsvd_page(&hal, &mut rsvd, 0, &fw, false);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("h2c_command", {
            let f = ctrl.h2c_command(&hal, &cmd);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("h2c_query", {
            let w = C2hWait {
                id: 0x0b,
                seq: None,
            };
            let f = ctrl.h2c_query(&hal, &cmd, &mut rxq, w, |_, _, _| {}, |_, _| {});
            assert_send(&f);
            size_of_val(&f)
        }),
        ("power_mode", {
            let f = ctrl.power_mode(&hal, true);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("deep_ps", {
            let f = ctrl.deep_ps(&hal, true, true);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("link_ps", {
            let f = ctrl.link_ps(&hal, true);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 4096, "{name} future is {size} bytes");
    }
    eprintln!("Controller<ZeroMmio>: {} bytes", size_of_val(&ctrl));
    eprintln!(
        "TxRing<HostDma<[u8; 8192]>, ZeroMmio>: {} bytes",
        size_of_val(&h2cq)
    );
}
