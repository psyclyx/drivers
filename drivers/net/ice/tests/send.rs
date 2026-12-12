//! The control futures are `Send` when the caller's types are: built over
//! `NopHal`, `ZeroMmio` and `HostDma`, never polled.

use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal, PciId, PciKey};
use ice::cq::ControlQueue;
use ice::ctrl::{Config, Controller};
use ice::quirks::dev_id;
use ice::regs::ADMINQ;
use ice::rx::{RxOptions, RxQueue};
use ice::tx::TxQueue;
use libie::Desc;
use libie::cq::Data;

type Ctl = Controller<ZeroMmio, HostDma<Vec<u8>>>;

fn ctrl() -> Ctl {
    let geo = ice::cq::ADMIN;
    let aq = ControlQueue::new(
        ADMINQ,
        HostDma::new(vec![0u8; geo.sq_bytes()], BusAddr(0x10_0000)),
        HostDma::new(vec![0u8; geo.rq_bytes()], BusAddr(0x20_0000)),
        geo,
    )
    .unwrap();
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, dev_id::E810C_SFP))).unwrap();
    Controller::new(ZeroMmio, aq, cfg).unwrap()
}

fn tx() -> TxQueue<ZeroMmio, HostDma<Vec<u8>>> {
    TxQueue::new(
        HostDma::new(vec![0u8; 64 * 16], BusAddr(0x1000)),
        ZeroMmio,
        0,
        64,
        8160,
    )
    .unwrap()
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let mut c = ctrl();
    let mut t = tx();
    let pkg = [0u8; 16];
    assert_send(&c.reset(&hal));
    assert_send(&c.discover(&hal));
    assert_send(&c.load_package(&hal, &pkg));
    assert_send(&c.add_vsi(&hal, 0, 1));
    assert_send(&c.start_tx_queue(&hal, &mut t));
    assert_send(&c.stop_tx_queue(&hal, &mut t));
    assert_send(&c.enable_rx_queue(&hal, 0));
    assert_send(&c.enable_link_events(&hal));
    assert_send(&c.global_reset(&hal, false));
    assert_send(&c.configure_link(&hal, true));
    assert_send(&c.phy_cfg(&hal, true));
    assert_send(&c.set_link(&hal, false));
    assert_send(&c.configure_rss(&hal));
    assert_send(&c.set_rss_lut(&hal, &[0u8; 64]));
    assert_send(&c.set_rss_key(&hal, &[0u8; 52]));
    let mut lut = [0u8; 64];
    assert_send(&c.read_rss_lut(&hal, &mut lut));
    assert_send(&c.read_rss_key(&hal));
    assert_send(&c.shutdown(&hal));
    assert_send(&c.command(&hal, Desc::direct(libie::opc::GET_VER), Data::None));
    let mut w = [0u16; 2];
    assert_send(&c.read_sr(&hal, 0x18, &mut w));
    let _ = RxQueue::new(
        HostDma::new(vec![0u8; 64 * 32], BusAddr(0x2000)),
        ZeroMmio,
        0,
        64,
        8160,
        RxOptions::default(),
    )
    .unwrap();
}

/// The size of the main control futures (README).
#[test]
fn control_future_sizes() {
    let hal = NopHal::new();
    let mut c = ctrl();
    let reset = core::mem::size_of_val(&c.reset(&hal));
    let discover = core::mem::size_of_val(&c.discover(&hal));
    let pkg = [0u8; 16];
    let load = core::mem::size_of_val(&c.load_package(&hal, &pkg));
    let vsi = core::mem::size_of_val(&c.add_vsi(&hal, 0, 1));
    let mut t = tx();
    let txq = core::mem::size_of_val(&c.start_tx_queue(&hal, &mut t));
    let cmd =
        core::mem::size_of_val(&c.command(&hal, Desc::direct(libie::opc::GET_VER), Data::None));
    let link = core::mem::size_of_val(&c.configure_link(&hal, true));
    let rss = core::mem::size_of_val(&c.configure_rss(&hal));
    eprintln!(
        "future sizes: reset {reset} B, discover {discover} B, load_package {load} B, add_vsi {vsi} B, start_tx_queue {txq} B, command {cmd} B, configure_link {link} B, configure_rss {rss} B"
    );
    assert!(reset < 16 * 1024 && discover < 16 * 1024 && load < 16 * 1024 && link < 16 * 1024);
}
