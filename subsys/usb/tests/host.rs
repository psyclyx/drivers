//! The `HostController` contract over the model host: a full completion
//! queue is backpressure, not loss; one transfer can be cancelled; a
//! borrowed host is a host. And the sync `PortMachine` driven by hand the
//! way an event loop that never holds the host across the debounce does.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

mod common;

use std::time::Duration;

use common::{World, fast, world, world_with};
use hw::{DmaBuffer, Segment};
use usb::enumerate::{self, Device};
use usb::host::{HostController, Polled, Transfer, transfer_msg};
use usb::hub::HubIrq;
use usb::port::{Action, PortMachine};
use usb::wire::ch9::Speed;
use usb::wire::hub::port_feature;
use usb_model::{ModelConfig, VirtualDevice};

fn keyboard_world(mc: ModelConfig) -> (World, Device) {
    let mut w = world_with(mc, fast());
    w.attach(1, VirtualDevice::keyboard(Speed::Full));
    w.bring_up().unwrap();
    let (dev, _) = w.devices[0].clone();
    (w, dev)
}

fn press(w: &World, n: u8) {
    w.host.with(|m, _| {
        let h = m.device_mut(1).unwrap().as_hid_mut().unwrap();
        for k in 0..n {
            h.reports.push_back(vec![0, 0, 4 + k, 0, 0, 0, 0, 0]);
        }
    });
}

#[test]
fn a_full_completion_queue_is_backpressure_not_loss() {
    let (mut w, dev) = keyboard_world(ModelConfig {
        completion_queue: 2,
        ..ModelConfig::default()
    });
    let buf = w.alloc(8 * 4);
    for k in 0..4u32 {
        let x = Transfer::new(
            0x81,
            Segment::new(buf.bus_addr().offset(u64::from(k) * 8), 8),
            k,
        );
        w.host.submit(&w.sim, dev.handle, x).unwrap();
    }
    press(&w, 4);
    assert_eq!(w.host.poll(&w.sim), Polled::Backpressure);
    let mut got = Vec::new();
    while let Some(c) = w.host.take_completion(dev.handle, 0x81) {
        got.push(c.token);
    }
    assert_eq!(got, [0, 1]);
    // The other two fit now.
    assert_eq!(w.host.poll(&w.sim), Polled::Progress);
    while let Some(c) = w.host.take_any_completion() {
        got.push(c.token);
    }
    assert_eq!(w.host.poll(&w.sim), Polled::Idle);
    assert_eq!(got, [0, 1, 2, 3], "every completion, once, in order");
}

#[test]
fn one_transfer_is_cancelled_the_others_complete() {
    let (mut w, dev) = keyboard_world(ModelConfig::default());
    let buf = w.alloc(8 * 3);
    for k in 1..=3u32 {
        let x = Transfer::new(
            0x81,
            Segment::new(buf.bus_addr().offset(u64::from(k) * 8 - 8), 8),
            k,
        );
        w.host.submit(&w.sim, dev.handle, x).unwrap();
    }
    let t = Duration::from_secs(1);
    let sim = w.sim.clone();
    assert_eq!(
        sim.run(w.host.cancel_transfer(&sim, dev.handle, 0x81, 2, t)),
        Ok(true)
    );
    assert_eq!(
        sim.run(w.host.cancel_transfer(&sim, dev.handle, 0x81, 2, t)),
        Ok(false)
    );
    press(&w, 3);
    let a = w.wait_completion(&dev, 0x81, t).unwrap();
    let b = w.wait_completion(&dev, 0x81, t).unwrap();
    assert_eq!((a.token, b.token), (1, 3));
    assert!(
        w.wait_completion(&dev, 0x81, Duration::from_millis(5))
            .is_none()
    );
}

#[allow(clippy::mut_mut)] // the point: `&mut HC` is itself a host
#[test]
fn a_borrowed_host_is_a_host() {
    let (mut w, dev) = keyboard_world(ModelConfig::default());
    press(&w, 1);
    let buf = w.alloc(8);
    let sim = w.sim.clone();
    let mut borrowed = &mut w.host;
    let n = sim.run(transfer_msg(
        &mut borrowed,
        &sim,
        dev.handle,
        Transfer::new(0x81, Segment::new(buf.bus_addr(), 8), 1),
        Duration::from_secs(1),
        Duration::from_micros(100),
    ));
    assert_eq!(n, Ok(8));
}

#[test]
fn configuration_keeps_its_raw_bytes() {
    let (w, _) = keyboard_world(ModelConfig::default());
    let (_, cfg) = &w.devices[0];
    let blob = w
        .host
        .with(|m, _| m.device_mut(1).unwrap().config_descriptor());
    assert!(cfg.raw_complete());
    assert_eq!(cfg.raw(), &blob[..]);
    // The HID class descriptor its interface's `extra` points at.
    let intf = &cfg.interfaces()[0];
    let mut walk = usb::DescriptorHeaders::in_range(cfg.raw(), intf.extra.clone());
    let hid = walk.find_kind(0x21).expect("HID descriptor");
    assert_eq!(hid.len, 9);
}

#[test]
fn hub_irq_is_an_enum() {
    let mut w = world();
    let cfg = w.cfg;
    let hub = &mut w.root;
    assert_eq!(hub.irq(&cfg, Ok(0b110)), HubIrq::Changed(0b110));
    assert_eq!(
        hub.irq(&cfg, Err(usb::TransferError::Cancelled)),
        HubIrq::Stop
    );
    for _ in 1..cfg.retries.hub_irq_errors {
        assert_eq!(
            hub.irq(&cfg, Err(usb::TransferError::TransactionError)),
            HubIrq::Resubmit
        );
    }
    assert_eq!(
        hub.irq(&cfg, Err(usb::TransferError::TransactionError)),
        HubIrq::Reset
    );
    assert!(hub.error);
    assert_eq!(
        hub.irq(&cfg, Err(usb::TransferError::TransactionError)),
        HubIrq::Resubmit
    );
}

/// The event loop drives the connect itself: between machine steps it
/// holds no borrow of the host, so other work (here: another device's
/// interrupt transfers) runs during the 2 s debounce window.
#[test]
fn port_machine_drives_a_connect_without_holding_the_host() {
    let (mut w, kbd) = keyboard_world(ModelConfig::default());
    let sim = w.sim.clone();
    let cfg = w.cfg;
    w.attach(2, VirtualDevice::keyboard(Speed::Low));
    sim.advance(Duration::from_millis(5));
    let ev = sim
        .run(
            w.root
                .port_event(&mut w.host, &sim, &cfg, &mut w.scratch, 2, true),
        )
        .unwrap();
    assert!(ev.connect_change);
    let (mut pm, mut action) = PortMachine::connect(
        sim.now(),
        &cfg,
        w.root.power_on_good_delay(&cfg),
        ev.status,
        ev.change,
    );
    let buf = w.alloc(8);
    let mut other_work = 0;
    let dev = loop {
        action = match action {
            Action::Poll {
                at,
                clear_connect_change,
            } => {
                if clear_connect_change {
                    let op = usb::PortOp::Clear(port_feature::C_CONNECTION);
                    sim.run(w.root.port_op(&mut w.host, &sim, &cfg, 2, op))
                        .unwrap();
                }
                // Meanwhile: the other keyboard's report.
                press(&w, 1);
                w.host
                    .submit(
                        &sim,
                        kbd.handle,
                        Transfer::new(0x81, Segment::new(buf.bus_addr(), 8), 9),
                    )
                    .unwrap();
                if w.wait_completion(&kbd, 0x81, Duration::from_millis(5))
                    .is_some()
                {
                    other_work += 1;
                }
                sim.advance_to(at);
                let (s, c) = sim
                    .run(
                        w.root
                            .port_status(&mut w.host, &sim, &cfg, &mut w.scratch, 2),
                    )
                    .unwrap();
                pm.on_status(sim.now(), s, c)
            }
            Action::Settled { status, .. } => {
                assert!(status.connected());
                pm.start()
            }
            Action::Init { attempt } => {
                let r = sim.run(enumerate::port_init(
                    &mut w.root,
                    &mut w.host,
                    &sim,
                    &cfg,
                    &mut w.scratch,
                    2,
                    attempt,
                    None,
                ));
                match r {
                    Ok(dev) => {
                        assert_eq!(pm.on_init(sim.now(), true, false), Action::Done);
                        break dev;
                    }
                    Err(_) => pm.on_init(sim.now(), false, true),
                }
            }
            a => panic!("{a:?}"),
        };
    };
    assert!(pm.is_done());
    assert_eq!(dev.speed, Speed::Low);
    assert!(
        other_work >= 4,
        "work ran during the debounce: {other_work}"
    );
}
