//! The control futures are `Send` when the caller's types are: built over
//! `NopHal`, `ZeroMmio` and `HostDma`, never polled. Their sizes go in the
//! README.

use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal, PciKey};
use i40e::adminq::Indirect;
use i40e::ctrl::{AqMemory, Config, Controller};
use i40e::quirks::{dev_id, pci_id};
use i40e::wire::cmd;

type D = HostDma<Vec<u8>>;

fn ctrl() -> Controller<ZeroMmio, D> {
    let mut cfg = Config::for_pci(PciKey::new(pci_id(dev_id::SFP_XL710))).unwrap();
    cfg.aq_len = 8;
    let page = |at: u64, len: usize| HostDma::new(vec![0u8; len], BusAddr(at));
    let mem = AqMemory {
        asq: page(0x10_0000, 8 * 32),
        asq_buf: page(0x20_0000, 4096),
        arq: page(0x30_0000, 8 * 32),
        arq_bufs: page(0x40_0000, 8 * 4096),
    };
    Controller::new(ZeroMmio, mem, cfg).unwrap()
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let mut c = ctrl();
    assert_send(&c.reset(&hal));
    assert_send(&c.init_adminq(&hal));
    assert_send(&c.discover(&hal));
    assert_send(&c.read_mac_addr(&hal));
    assert_send(&c.setup_switch(&hal));
    assert_send(&c.up(&hal));
    assert_send(&c.down(&hal));
    assert_send(&c.service(&hal));
    assert_send(&c.shutdown(&hal));
    assert_send(&c.update_link(&hal));
    assert_send(&c.validate_nvm_checksum(&hal));
    assert_send(&c.read_nvm_word(&hal, 0));
    let mut words = [0u16; 4];
    assert_send(&c.read_nvm(&hal, 0, &mut words));
    assert_send(&c.admin(&hal, cmd::get_version(), Indirect::None));
}

/// The size of the main control futures (README).
#[test]
fn control_future_sizes() {
    let hal = NopHal::new();
    let mut c = ctrl();
    let reset = core::mem::size_of_val(&c.reset(&hal));
    let aq = core::mem::size_of_val(&c.init_adminq(&hal));
    let disc = core::mem::size_of_val(&c.discover(&hal));
    let sw = core::mem::size_of_val(&c.setup_switch(&hal));
    let up = core::mem::size_of_val(&c.up(&hal));
    let down = core::mem::size_of_val(&c.down(&hal));
    let svc = core::mem::size_of_val(&c.service(&hal));
    let nvm = core::mem::size_of_val(&c.validate_nvm_checksum(&hal));
    let admin = core::mem::size_of_val(&c.admin(&hal, cmd::get_version(), Indirect::None));
    eprintln!(
        "future sizes: reset {reset} B, init_adminq {aq} B, discover {disc} B, setup_switch {sw} B, \
         up {up} B, down {down} B, service {svc} B, validate_nvm_checksum {nvm} B, admin {admin} B"
    );
    assert!(reset < 16 * 1024 && aq < 16 * 1024 && sw < 16 * 1024 && svc < 16 * 1024);
}
