//! TX FIFO resizing (`tx-fifo-resize`): the configuration check, the
//! FIFOs cleared at SET_CONFIGURATION, each IN endpoint's FIFO sized at
//! enable after ep0's, and the model's check that every FIFO lies inside
//! the TX RAM.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use common::*;
use dwc3::quirks::Quirks;
use dwc3::regs::GTXFIFOSIZ;
use dwc3::wire::fifo;
use dwc3_model::ModelConfig;
use hw::Mmio;
use usb::wire::ch9::Speed;

fn resizing() -> (ModelConfig, dwc3::Config) {
    let cfg = ModelConfig::default();
    let mut config = config_for(&cfg);
    config.props = config.props.with(Quirks::TX_FIFO_RESIZE);
    (cfg, config)
}

#[test]
fn in_endpoints_get_fifos_after_ep0s() {
    let (cfg, config) = resizing();
    let mut w = world_with(cfg, &config);
    let mut g = bring_up(&mut w);
    // The composite layer checks its configuration (two IN endpoints at
    // most) before binding; eight would not fit 1024 words.
    g.check_config(2).expect("two IN endpoints fit");
    let e = g.check_config(8).unwrap_err();
    assert_eq!(
        e,
        dwc3::Invalid::TxFifo {
            need: 8 * 129 + 1 + 8,
            have: 1024
        }
        .into()
    );
    let mut f = Function::new(&w.sim);
    for h in plug(&mut w, &mut g, Speed::High) {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    let r = w.sim.mmio();
    // DWC_usb3 3.30a, 64-bit bus: 129 + 1 words a packet. ep0 IN holds
    // 0x42 words; max_cfg_eps is 8 now (the failed check raised it), so
    // one packet each is reserved for 8 endpoints: 1024 - 8 * 131 - 66 < 0
    // and the bulk IN endpoint gets one packet only.
    let one = fifo::tx_fifo_size(64, 1, false);
    assert_eq!(one, 130);
    assert_eq!(r.read(GTXFIFOSIZ.at(1, 4)), (0x42 << 16) | (one + 1));
    // The other IN FIFOs were cleared at SET_CONFIGURATION.
    for n in 2..8 {
        assert_eq!(r.read(GTXFIFOSIZ.at(n, 4)), 0, "GTXFIFOSIZ({n})");
    }
    assert_eq!(
        w.sim.with_device(|m, _| m.violations().to_vec()),
        Vec::<String>::new()
    );
}

#[test]
fn a_bulk_endpoint_gets_two_packets_at_high_speed() {
    let (cfg, config) = resizing();
    let mut w = world_with(cfg, &config);
    let mut g = bring_up(&mut w);
    g.check_config(2).expect("fits");
    let mut f = Function::new(&w.sim);
    for h in plug(&mut w, &mut g, Speed::High) {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    // Two endpoints reserved (262 words) after ep0's 66: 696 left, the
    // bulk endpoint wants one more packet.
    let r = w.sim.mmio();
    assert_eq!(r.read(GTXFIFOSIZ.at(1, 4)), (0x42 << 16) | (130 + 131));
    assert_eq!(
        w.sim.with_device(|m, _| m.violations().to_vec()),
        Vec::<String>::new()
    );
    // And the data path still runs through it.
    f.transmit(&w.sim, &mut g, &pattern(1500, 4), 1, false);
    w.sim.with_device(|m, _| m.bulk_in(3));
    let res = settle(&mut w, &mut g, &mut f);
    assert_eq!(
        res,
        [dwc3_model::HostResult::BulkIn {
            ep: 3,
            data: pattern(1500, 4)
        }]
    );
}

#[test]
fn without_the_property_nothing_is_touched() {
    let cfg = ModelConfig::default();
    let (w, mut g, _f) = configured_with(cfg.clone(), &config_for(&cfg), Speed::High);
    g.check_config(30).expect("not resizing: nothing to check");
    let r = w.sim.mmio();
    assert_eq!(r.read(GTXFIFOSIZ.at(1, 4)), (0x42 << 16) | 0x84);
}
