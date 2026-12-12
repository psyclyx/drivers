//! The control futures are `Send` when the caller's types are: built over
//! `NopHal`, `ZeroMmio` and `HostDma`, never polled.

use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal, PciId, PciKey};
use ixgbe::ctrl::{Config, Controller, RxMode};
use ixgbe::quirks::dev_id;
use ixgbe::rx::RxQueue;
use ixgbe::tx::TxQueue;

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, dev_id::I82599_SFP))).unwrap();
    // ZeroMmio reads STATUS as zero: a present device.
    let mut ctrl = Controller::new(ZeroMmio, cfg).unwrap();
    let mut tx = TxQueue::new(
        HostDma::new(vec![0u8; 1024], BusAddr(0x1000)),
        ZeroMmio,
        0,
        64,
        8192,
    )
    .unwrap();
    let mut rx = RxQueue::new(
        HostDma::new(vec![0u8; 1024], BusAddr(0x2000)),
        ZeroMmio,
        0,
        64,
        8192,
        ctrl.rx_options(),
    )
    .unwrap();
    assert_send(&ctrl.reset(&hal));
    assert_send(&ctrl.validate_nvm_checksum(&hal));
    assert_send(&ctrl.configure(&hal, &mut tx, &mut rx, RxMode::default()));
    assert_send(&ctrl.up(&hal));
    assert_send(&ctrl.watchdog(&hal));
    assert_send(&ctrl.down(&hal));
    assert_send(&ctrl.read_sfp_byte(&hal, 0));
    assert_send(&ctrl.module_info(&hal));
    assert_send(&ctrl.read_phy(&hal, 1, 2));
}

/// The size of the main control futures (README).
#[test]
fn control_future_sizes() {
    let hal = NopHal::new();
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, dev_id::I82599_SFP))).unwrap();
    let mut ctrl = Controller::new(ZeroMmio, cfg).unwrap();
    let reset = core::mem::size_of_val(&ctrl.reset(&hal));
    let up = core::mem::size_of_val(&ctrl.up(&hal));
    let wd = core::mem::size_of_val(&ctrl.watchdog(&hal));
    let val = core::mem::size_of_val(&ctrl.validate_nvm_checksum(&hal));
    let mut tx = TxQueue::new(
        HostDma::new(vec![0u8; 1024], BusAddr(0x1000)),
        ZeroMmio,
        0,
        64,
        8192,
    )
    .unwrap();
    let mut rx = RxQueue::new(
        HostDma::new(vec![0u8; 1024], BusAddr(0x2000)),
        ZeroMmio,
        0,
        64,
        8192,
        ctrl.rx_options(),
    )
    .unwrap();
    let conf = core::mem::size_of_val(&ctrl.configure(&hal, &mut tx, &mut rx, RxMode::default()));
    eprintln!(
        "future sizes: reset {reset} B, validate {val} B, configure {conf} B, up {up} B, watchdog {wd} B"
    );
    assert!(reset < 16 * 1024 && up < 16 * 1024 && wd < 16 * 1024);
}
