//! Controller slot and control-buffer ownership across enumeration.
mod common;

use common::{World, fast, hs_storage, world, world_with};
use core::{
    pin::pin,
    task::{Context, Waker},
};
use hw::{BusAddr, Segment, time::ms};
use proptest::prelude::*;
use usb::{
    Device, DeviceHandle, DeviceState, Error, Invalid, SetupPacket, Speed, TransferError, Wait,
    enumerate,
    host::control_fits,
    wire::hub::{self, PortChange, PortStatus},
};
use usb_model::{Fault, ModelConfig, VirtualDevice};

fn one_slot() -> World {
    let mut w = world_with(
        ModelConfig {
            max_slots: 1,
            ..ModelConfig::default()
        },
        fast(),
    );
    w.attach(1, hs_storage(4));
    w.sim
        .run(w.root.activate(&mut w.host, &w.sim, &w.cfg, &mut w.scratch))
        .unwrap();
    w
}

fn init(w: &mut World, existing: Option<&Device>) -> usb::Result<Device> {
    w.sim.run(enumerate::port_init(
        &mut w.root,
        &mut w.host,
        &w.sim,
        &w.cfg,
        &mut w.scratch,
        1,
        0,
        existing,
    ))
}

#[test]
fn failed_attempt_releases_only_new_slots() {
    let mut w = one_slot();
    for _ in 0..6 {
        for _ in 0..w.cfg.retries.set_address {
            w.host.inject(Fault::AddressFails);
        }
        assert!(init(&mut w, None).is_err());
        assert!(w.root.pending.is_none());
        assert!(w.host.with(|m, _| m.slot_device(DeviceHandle(1)).is_none()));
    }
    let dev = init(&mut w, None).unwrap();
    assert_eq!(dev.handle, DeviceHandle(1));
    for _ in 0..w.cfg.retries.set_address {
        w.host.inject(Fault::AddressFails);
    }
    assert!(init(&mut w, Some(&dev)).is_err());
    assert!(w.host.with(|m, _| m.slot_device(dev.handle).is_some()));
    assert_eq!(init(&mut w, Some(&dev)).unwrap().handle, dev.handle);
}

#[test]
fn failed_disable_retains_ownership_until_acknowledged() {
    let mut w = one_slot();
    for _ in 0..w.cfg.retries.set_address {
        w.host.inject(Fault::AddressFails);
    }
    w.host.inject(Fault::DisableFails);
    let busy = TransferError::Busy.during(Wait::DisableDevice);
    assert_eq!(init(&mut w, None), Err(busy));
    assert_eq!(w.root.pending, Some(DeviceHandle(1)));
    w.host.inject(Fault::DisableFails);
    assert_eq!(init(&mut w, None), Err(busy));
    assert_eq!(
        w.host
            .with(|m, _| m.log.iter().filter(|s| s.starts_with("enable ")).count()),
        1
    );
    let mut dev = init(&mut w, None).unwrap();
    w.root.set_attached(1, true);
    assert!(w.root.pending.is_none());
    w.host.inject(Fault::DisableFails);
    assert_eq!(
        w.sim.run(enumerate::disconnect(
            &mut w.root,
            &mut w.host,
            &w.sim,
            &w.cfg,
            &mut dev
        )),
        Err(busy)
    );
    assert_eq!(dev.state, DeviceState::Address);
    assert_ne!(w.root.attached & 2, 0);
    w.sim
        .run(enumerate::disconnect(
            &mut w.root,
            &mut w.host,
            &w.sim,
            &w.cfg,
            &mut dev,
        ))
        .unwrap();
    assert_eq!(dev.state, DeviceState::NotAttached);
    assert_eq!(w.root.attached & 2, 0);
}

#[test]
fn cancellation_during_reset_keeps_the_handle_for_cleanup() {
    let mut w = one_slot();
    let sim = w.sim.clone();
    {
        let mut f = pin!(enumerate::port_init(
            &mut w.root,
            &mut w.host,
            &sim,
            &w.cfg,
            &mut w.scratch,
            1,
            0,
            None
        ));
        let mut cx = Context::from_waker(Waker::noop());
        for _ in 0..24 {
            assert!(f.as_mut().poll(&mut cx).is_pending());
            if sim.with_device(|m, _| m.slot_device(DeviceHandle(1)).is_some()) {
                break;
            }
            sim.advance(ms(100));
        }
    }
    assert_eq!(w.root.pending, Some(DeviceHandle(1)));
    sim.run(w.root.release_pending(&mut w.host, &sim, &w.cfg))
        .unwrap();
    assert_eq!(init(&mut w, None).unwrap().handle, DeviceHandle(1));
}

#[test]
fn old_scheme_retry_does_not_issue_set_address_twice() {
    let mut w = world();
    w.cfg.retries.get_maxpacket0 = 1;
    let mut device = VirtualDevice::keyboard(Speed::Super);
    device.faults.stall_next_control = true;
    w.attach(5, device);
    w.bring_up().unwrap();
    assert_eq!(
        w.host
            .with(|m, _| m.log.iter().filter(|s| s.starts_with("address ")).count()),
        1
    );
    assert_eq!(w.devices[0].0.address, 1);
}

#[test]
fn bad_ports_and_short_scratch_never_publish_dma() {
    let mut w = one_slot();
    let ops = w.host.ops();
    for port in [0, 7, 32, 128, 255] {
        let err = Error::Invalid(Invalid::Port(port));
        assert_eq!(
            w.sim.run(
                w.root
                    .port_event(&mut w.host, &w.sim, &w.cfg, &mut w.scratch, port, true)
            ),
            Err(err)
        );
        assert_eq!(
            w.sim.run(enumerate::port_connect(
                &mut w.root,
                &mut w.host,
                &w.sim,
                &w.cfg,
                &mut w.scratch,
                port,
                PortStatus(0),
                PortChange(0)
            )),
            Err(err)
        );
        w.root.set_attached(port, true);
        assert_eq!(w.root.attached, 0);
        assert!(!w.root.warm_reset_required(PortStatus(0), true, port));
    }
    let mut small = w.alloc(17);
    let err = Error::Invalid(Invalid::BufferTooSmall { need: 18, have: 17 });
    assert_eq!(
        w.sim.run(enumerate::port_init(
            &mut w.root,
            &mut w.host,
            &w.sim,
            &w.cfg,
            &mut small,
            1,
            0,
            None
        )),
        Err(err)
    );
    assert_eq!(ops, w.host.ops());
    let dev = init(&mut w, None).unwrap();
    let ops = w.host.ops();
    assert_eq!(
        w.sim.run(enumerate::get_descriptor(
            &mut w.host,
            &w.sim,
            &w.cfg,
            &dev,
            &mut small,
            1,
            0,
            18,
            Wait::DeviceDescriptor
        )),
        Err(err)
    );
    assert_eq!(ops, w.host.ops());
}

#[test]
fn tt_clear_selects_single_or_per_port_and_both_control_directions() {
    for multi in [false, true] {
        let mut w = world();
        let mut hub = VirtualDevice::hub(Speed::High, 3);
        let state = hub.as_hub_mut().unwrap();
        state.multi_tt = multi;
        state.think_time = 3;
        assert!(state.attach(3, VirtualDevice::keyboard(Speed::Full)));
        w.attach(1, hub);
        w.bring_up().unwrap();
        let hub = &w.hubs[1];
        let tt = hub.tt.unwrap();
        assert_eq!(tt.multi, multi);
        assert_eq!(tt.think_time_ns, 4 * 666);
        let child = &w.devices[1].0;
        assert_eq!(child.topology.tt, Some((w.devices[0].0.handle, 3, multi)));
        let info = hub::tt_devinfo(0, child.address, 0, false);
        w.sim
            .run(hub.clear_tt_buffer(&mut w.host, &w.sim, &w.cfg, info, 3))
            .unwrap();
        w.host.with(|m, _| {
            let d = m.device_mut(1).unwrap();
            let index = if multi { 3 } else { 1 };
            assert_eq!(d.as_hub_mut().unwrap().multi_active, multi);
            assert!(d.requests.ends_with(&[
                hub::clear_tt_buffer(info | 0x8000, index),
                hub::clear_tt_buffer(info, index)
            ]));
        });
    }
}

proptest! {
    #[test]
    fn control_span_respects_wlength(addr:u64, len:u16, need:u16) {
        let setup=SetupPacket::new(0x80,6,0,0,need);
        let seg=Segment::new(BusAddr(addr),u32::from(len));
        let fits = u128::from(addr)+u128::from(need)<=1u128<<64;
        prop_assert_eq!(control_fits(setup,Some(seg)), need<=len && fits);
        prop_assert_eq!(control_fits(setup,None), need==0);
    }
}
