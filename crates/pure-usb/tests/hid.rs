//! HID boot keyboard and mouse over the bus model: probe, start
//! (SET_PROTOCOL boot, SET_IDLE 0), LEDs, the report path and its error
//! handling.

mod common;

use core::time::Duration;

use common::*;
use pure_hw::DmaBuffer;
use pure_usb::class::hid::{BootInterface, BootKind, Keyboard, resubmit_after};
use pure_usb::host::{HostController, TransferError};
use pure_usb::wire::ch9::Speed;
use pure_usb::wire::hid::{MouseReport, led};
use pure_usb_model::VirtualDevice;

fn keyboard_world() -> (World, pure_usb::Device, BootInterface) {
    let mut w = world();
    w.attach(1, VirtualDevice::keyboard(Speed::Full));
    w.bring_up().unwrap();
    let (dev, cfg) = w.devices[0].clone();
    let k = BootInterface::probe(&cfg, 0).unwrap();
    (w, dev, k)
}

#[test]
fn probe_and_start_keyboard() {
    let (mut w, dev, k) = keyboard_world();
    assert_eq!(k.kind, BootKind::Keyboard);
    assert_eq!(k.interface, 0);
    assert_eq!(k.endpoint.address, 0x81);
    assert_eq!(k.report_len, 8);
    let sim = w.sim.clone();
    sim.run(k.start(&mut w.host, &sim, &w.cfg, &dev)).unwrap();
    let (boot, idle) = w.host.with(|m, _| {
        let h = m.device_mut(1).unwrap().as_hid_mut().unwrap();
        (h.boot_protocol, h.idle)
    });
    assert!(boot);
    assert_eq!(idle, Some(0));
    let mut iobuf = w.alloc(8);
    sim.run(k.set_leds(
        &mut w.host,
        &sim,
        &w.cfg,
        &dev,
        &mut iobuf,
        led::CAPS_LOCK | led::NUM_LOCK,
    ))
    .unwrap();
    let leds = w
        .host
        .with(|m, _| m.device_mut(1).unwrap().as_hid_mut().unwrap().leds);
    assert_eq!(leds, Some(0x03));
    assert!(BootInterface::probe(&w.devices[0].1, 1).is_none());
}

#[test]
fn reports_become_key_events() {
    let (mut w, dev, k) = keyboard_world();
    let sim = w.sim.clone();
    sim.run(k.start(&mut w.host, &sim, &w.cfg, &dev)).unwrap();
    let buf = w.alloc(8);
    let seg = pure_hw::Segment::new(buf.bus_addr(), 8);
    let mut kb = Keyboard::new();
    // Nothing pressed: the transfer stays pending (NAK).
    k.submit(&mut w.host, &sim, &dev, seg, 1).unwrap();
    assert!(
        w.wait_completion(&dev, 0x81, Duration::from_millis(20))
            .is_none()
    );
    // Press shift+a, then release a.
    w.host.with(|m, _| {
        let h = m.device_mut(1).unwrap().as_hid_mut().unwrap();
        h.reports.push_back(vec![0x02, 0, 4, 0, 0, 0, 0, 0]);
        h.reports.push_back(vec![0x02, 0, 0, 0, 0, 0, 0, 0]);
    });
    let mut all = Vec::new();
    for token in 2..4 {
        let c = w
            .wait_completion(&dev, 0x81, Duration::from_millis(20))
            .unwrap();
        assert_eq!(resubmit_after(&c.status), Some(true));
        assert_eq!(c.transferred, 8);
        let ev = kb.report(&bytes(&buf, c.transferred as usize)[..]);
        all.extend_from_slice(ev.as_slice());
        k.submit(&mut w.host, &sim, &dev, seg, token).unwrap();
    }
    let codes: Vec<_> = all.iter().map(|e| (e.keycode, e.pressed)).collect();
    // KEY_LEFTSHIFT 42, KEY_A 30.
    assert_eq!(codes, vec![(42, true), (30, true), (30, false)]);
    // Cancel the outstanding transfer (usb_kill_urb).
    sim.run(
        w.host
            .cancel(&sim, dev.handle, 0x81, Duration::from_secs(1)),
    )
    .unwrap();
    w.host.poll(&sim);
    assert!(w.host.take_completion(dev.handle, 0x81).is_none());
}

#[test]
fn errors_resubmit_and_disconnect_stops() {
    let (mut w, dev, k) = keyboard_world();
    let sim = w.sim.clone();
    let buf = w.alloc(8);
    let seg = pure_hw::Segment::new(buf.bus_addr(), 8);
    w.host
        .with(|m, _| m.device_mut(1).unwrap().faults.transaction_error_next = true);
    k.submit(&mut w.host, &sim, &dev, seg, 1).unwrap();
    let c = w
        .wait_completion(&dev, 0x81, Duration::from_millis(5))
        .unwrap();
    assert_eq!(c.status, Err(TransferError::TransactionError));
    assert_eq!(resubmit_after(&c.status), Some(false));
    // The host halted the endpoint; reset it and carry on.
    sim.run(
        w.host
            .reset_endpoint(&sim, dev.handle, 0x81, Duration::from_secs(1)),
    )
    .unwrap();
    w.host.with(|m, _| {
        m.device_mut(1)
            .unwrap()
            .as_hid_mut()
            .unwrap()
            .reports
            .push_back(vec![0, 0, 5, 0, 0, 0, 0, 0]);
    });
    k.submit(&mut w.host, &sim, &dev, seg, 2).unwrap();
    let c = w
        .wait_completion(&dev, 0x81, Duration::from_millis(5))
        .unwrap();
    assert!(c.status.is_ok());
    // Unplug: the next transfer reports the device gone.
    w.host.with(|m, _| m.detach(1));
    k.submit(&mut w.host, &sim, &dev, seg, 3).unwrap();
    let c = w
        .wait_completion(&dev, 0x81, Duration::from_millis(5))
        .unwrap();
    assert_eq!(resubmit_after(&c.status), None);
}

#[test]
fn boot_mouse_reports() {
    let mut w = world();
    w.attach(2, VirtualDevice::mouse(Speed::Low));
    w.bring_up().unwrap();
    let (dev, cfg) = w.devices[0].clone();
    let m = BootInterface::probe(&cfg, 0).unwrap();
    assert_eq!(m.kind, BootKind::Mouse);
    let sim = w.sim.clone();
    sim.run(m.start(&mut w.host, &sim, &w.cfg, &dev)).unwrap();
    let buf = w.alloc(8);
    w.host.with(|mm, _| {
        mm.device_mut(2)
            .unwrap()
            .as_hid_mut()
            .unwrap()
            .reports
            .push_back(vec![0x01, 0xfb, 3, 0]);
    });
    m.submit(
        &mut w.host,
        &sim,
        &dev,
        pure_hw::Segment::new(buf.bus_addr(), 8),
        1,
    )
    .unwrap();
    let c = w
        .wait_completion(&dev, 0x81, Duration::from_millis(20))
        .unwrap();
    let r = MouseReport::parse(&bytes(&buf, c.transferred as usize)[..]);
    assert_eq!(
        r,
        MouseReport {
            buttons: 1,
            dx: -5,
            dy: 3,
            wheel: 0
        }
    );
}
