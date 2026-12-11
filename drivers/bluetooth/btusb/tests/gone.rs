//! Surprise removal of the host controller at every host operation
//! (`ModelHost::vanish_after(k)` through `usb_model::sweep`) over the
//! dongle's enumeration, `identify`, open, the setup hook, the HCI init,
//! an ACL connection with data echoed back, and close. Each run must end
//! in an error whose kind is Gone (the HCI core's `Error::Gone` from a
//! transport that reported `XportError::Gone`): never a panic, a hang or
//! `Ok`.

mod common;

use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::{BdAddr, Inbound, PacketType, TxError, XportError};
use bt_hci_model::{Harness, ModelConfig};
use btusb::BtUsb;
use btusb::transport::{CMD_BUFFER, RX_BUFFER};
use btusb_model::{UsbOptions, dongle};
use common::*;
use hw::error::Kind;
use hw::{DmaBuffer, Segment};
use usb::enumerate::{self, Connect};
use usb::hub::Hub;
use usb_model::ModelHost;
use usb_model::sweep::{End, run_bounded};

macro_rules! step {
    ($what:literal, $sim:expr, $start:expr, $fut:expr) => {
        match run_bounded($sim, $start, $fut) {
            None => return Err(End::Hung($what)),
            Some(Err(e)) => return Err(End::err($what, e.kind(), &e)),
            Some(Ok(v)) => v,
        }
    };
}

/// Returns the host operations bring-up took, for the sweep's split.
fn path(sim: &S, host: &mut ModelHost) -> Result<u64, End> {
    let start = sim.now();
    let ucfg = usb::Config::LINUX;
    let mut scratch = sim.alloc(4096, 64);
    let mut root = Hub::root(host);
    step!(
        "activate",
        sim,
        start,
        root.activate(host, sim, &ucfg, &mut scratch)
    );
    let ev = step!(
        "port_event",
        sim,
        start,
        root.port_event(host, sim, &ucfg, &mut scratch, 1, true)
    );
    let c = step!(
        "port_connect",
        sim,
        start,
        enumerate::port_connect(
            &mut root,
            host,
            sim,
            &ucfg,
            &mut scratch,
            1,
            ev.status,
            ev.change
        )
    );
    let Connect::Device(mut dev) = c else {
        return Err(End::err("nothing on port 1", Kind::Device, &()));
    };
    let config: Cfg = step!(
        "configure",
        sim,
        start,
        enumerate::configure(host, sim, &ucfg, &mut dev, &mut scratch)
    );
    let cfg = btusb::Config::LINUX;
    let (layout, binding) = step!(
        "identify",
        sim,
        start,
        btusb::identify(host, sim, &cfg, &dev, &config, &mut scratch)
    );
    let x = BtUsb::new(
        host.clone(),
        dev,
        layout,
        binding,
        sim.alloc(RX_BUFFER, 64),
        sim.alloc(CMD_BUFFER, 64),
        cfg,
    )
    .map_err(|e| End::err("new", e.kind(), &e))?;
    let mut hci = Harness::new(
        x,
        bt_hci::Config {
            quirks: bt_hci::Config::LINUX.quirks.with(binding.quirks),
            ..bt_hci::Config::LINUX
        },
    );
    step!("open", sim, start, hci.open(sim));
    {
        let (ctl, mut link) = hci.split();
        step!(
            "setup",
            sim,
            start,
            btusb::setup::run(
                ctl,
                &mut link,
                sim,
                binding.setup,
                dev.descriptor.device_version
            )
        );
    }
    step!("init", sim, start, hci.init(sim));
    let up = host.ops();
    let peer = BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
    let h = step!("connect", sim, start, hci.create_connection(sim, peer)).handle;
    let mut buf = sim.alloc(64, 64);
    let hdr = AclHeader {
        handle: h,
        pb: ACL_START,
        bc: 0,
        dlen: 4,
    };
    buf.write_bytes(0, &hdr.to_bytes());
    buf.write_bytes(4, &[9, 8, 7, 6]);
    buf.sync_for_device(0, 8);
    match hci.send_data(sim, PacketType::Acl, h, Segment::new(buf.bus_addr(), 8), 1) {
        Ok(()) => {}
        Err(TxError::Transport(XportError::Gone)) => {
            return Err(End::err("send", Kind::Gone, &XportError::Gone));
        }
        Err(e) => return Err(End::err("send", Kind::Device, &e)),
    }
    let mut echoed = false;
    for _ in 0..50 {
        sim.advance(ms(1));
        while let Some(p) = hci.poll(sim).map_err(|e| End::err("poll", e.kind(), &e))? {
            echoed |= matches!(p, Inbound::Acl { .. });
        }
        if echoed {
            break;
        }
    }
    if !echoed {
        return Err(End::Hung("echo"));
    }
    step!("close", sim, start, hci.close(sim));
    Ok(up)
}

fn one(k: Option<u64>) -> (End, u64, u64) {
    let (sim, mut host) = ModelHost::world(usb_model::ModelConfig::default());
    let mut m = ModelConfig::dual_mode();
    m.acl_echo = true;
    host.with(|u, _| u.attach(1, dongle(model(m, UsbOptions::default()))));
    if let Some(k) = k {
        host.vanish_after(k);
    }
    match path(&sim, &mut host) {
        Ok(up) => (End::Ok, host.ops(), up),
        Err(e) => (e, host.ops(), 0),
    }
}

#[test]
fn host_removal_at_every_operation_is_gone() {
    let (clean, total, up) = one(None);
    assert_eq!(clean, End::Ok, "the path works with the host present");
    eprintln!("{total} host operations in a clean run, {up} in bring-up");
    let mut bad = Vec::new();
    for k in 0..total {
        match std::panic::catch_unwind(|| one(Some(k)).0) {
            Ok(End::Err(_, Kind::Gone, _)) => {}
            Ok(other) => bad.push(format!("k={k}: {other:?}")),
            Err(p) => bad.push(format!(
                "k={k}: panic: {}",
                p.downcast_ref::<String>().map_or("?", String::as_str)
            )),
        }
    }
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}
